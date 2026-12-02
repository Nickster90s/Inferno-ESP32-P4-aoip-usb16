#include "jitterbuf.h"
#include "aoip_wire.h"
#include "rate.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <assert.h>
#include "esp_heap_caps.h"
#include "esp_attr.h"

#define FRAME_BYTES (AP_NCH * 3)

// 4096 frames x 16 ch x 3 bytes = 192 KiB of internal SRAM.
// On the heap: it does not fit the linker's .bss region next to TinyUSB's FIFOs.
static uint8_t (*s_ring)[FRAME_BYTES];
#define RING_BYTES ((size_t)AP_RING_FRAMES * FRAME_BYTES)

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile int64_t  s_play;   // absolute index of the next frame the pump takes
static bool     s_anchored;
static uint64_t s_rx_head;
static jb_stats_t s_st;
static volatile bool s_mute;

// Volume belongs to the host on a USB interface; only mute is kept (the web
// page mutes during a firmware update).
void jb_set_gain_db(int db) { (void)db; }
int  jb_get_gain_db(void) { return 0; }
void jb_set_mute(bool on) { s_mute = on; }
bool jb_get_mute(void) { return s_mute; }
uint32_t jb_take_isr_max_us(void) { return 0; }

void jb_init(void)
{
    s_ring = heap_caps_calloc(1, RING_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    assert(s_ring);
    memset(&s_st, 0, sizeof(s_st));
    s_rx_head = 0;
}

bool jb_ready(void) { return true; }

void jb_reset(uint64_t playout_idx)
{
    portENTER_CRITICAL(&s_mux);
    s_play = (int64_t)playout_idx;
    s_rx_head = playout_idx;
    s_anchored = true;
    portEXIT_CRITICAL(&s_mux);
    memset(s_ring, 0, RING_BYTES);
}

uint64_t jb_playout_idx(void)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    int64_t v = s_play;
    portEXIT_CRITICAL_SAFE(&s_mux);
    return (uint64_t)v;
}

uint64_t jb_rx_head(void)
{
    portENTER_CRITICAL(&s_mux);
    uint64_t v = s_rx_head;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

void jb_step_playout(int64_t delta_frames)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    s_play += delta_frames;
    s_st.playout_steps++;
    portEXIT_CRITICAL_SAFE(&s_mux);
    memset(s_ring, 0, RING_BYTES);
}

bool jb_write(uint64_t first_idx, uint32_t nframes,
              uint32_t nslots, const int8_t *slot_to_ch, const uint8_t *be24)
{
    if (nframes == 0 || nslots == 0) { s_st.pkt_malformed++; return false; }
    if (!s_anchored) return false;

    // No lock on the per-packet path (24000/s): the pump is the only writer of
    // s_play, so read it until two readings agree.
    int64_t read_a;
    do { read_a = s_play; } while (read_a != s_play);

    // Signed difference of two 64-bit indices, never a plain unsigned subtract.
    int64_t ahead = (int64_t)first_idx - read_a;
    if (ahead + (int64_t)nframes <= 0) { s_st.pkt_late++; return false; }
    if (ahead + (int64_t)nframes > AP_FUTURE_GUARD_FRAMES) { s_st.pkt_future++; return false; }

    const uint8_t *src = be24;
    for (uint32_t f = 0; f < nframes; f++, src += nslots * 3) {
        int64_t a = (int64_t)first_idx + f;
        if (a < read_a) { s_st.frames_part_late++; continue; }   // partially late: keep the rest
        uint8_t *row = s_ring[(uint64_t)a & AP_RING_MASK];
        const uint8_t *p = src;
        for (uint32_t s = 0; s < nslots; s++, p += 3) {
            int8_t ch = slot_to_ch[s];
            if (ch >= 0 && ch < AP_NCH) {
                // wire: 24-bit big endian; USB: 24-bit little endian
                uint8_t *d = row + ch * 3;
                d[0] = p[2]; d[1] = p[1]; d[2] = p[0];
            }
        }
    }

    // s_rx_head has one writer too (this task; a reset aside), and its
    // readers only use it for statistics.
    uint64_t end = first_idx + nframes;
    if ((int64_t)end - (int64_t)s_rx_head > 0) s_rx_head = end;
    s_st.pkt_written++;
    return true;
}

int64_t IRAM_ATTR jb_play_peek(void)
{
    int64_t a;
    do { a = s_play; } while (a != s_play);      // one writer: two equal readings are a whole value
    return a;
}

// WORD-WISE WRITE, STRAIGHT FROM THE ETHERNET DMA BUFFER (eth_ts.c, aoip_rx.c).
//
// `src` is the driver's NON-CACHED view of the frame, at the 32-bit word that
// holds the first sample's most significant byte in ITS top byte: the samples
// start at byte 51 of the frame (14 Ethernet + 20 IP + 8 UDP + 9 audio header),
// which is 3 mod 4. Every access to that memory is a bus access (~70 ns), so
// each word is read exactly once and never copied first: 4 samples = 12 wire
// bytes = 3 loads, 3 shifts-and-ors, 3 stores, against a 61-word copy followed
// by a byte loop with a branch per sample.
//
// Only for a flow whose slots are `nslots` (a multiple of 4) CONSECUTIVE
// channels starting at `ch0` (a multiple of 4): then the destination in the
// ring row (48 bytes, word aligned) is word aligned too. Anything else takes
// jb_write(). Wire is 24-bit big endian, the ring (USB) little endian:
//
//     wire bytes  b0 b1 b2 | b3 b4 b5 | b6 b7 b8 | b9 b10 b11      (b0 = top byte of C)
//     ring bytes  b2 b1 b0 | b5 b4 b3 | b8 b7 b6 | b11 b10 b9
//
// `peaks` (may be NULL): max |sample| per slot of this packet, 24-bit.
typedef uint32_t __attribute__((may_alias)) u32a_t;

bool jb_write_be24_words(uint64_t first_idx, uint32_t nframes, uint32_t nslots, uint32_t ch0,
                         const volatile uint32_t *src, uint32_t *peaks)
{
    if (!s_anchored) return false;
    const int64_t read_a = jb_play_peek();
    const int64_t ahead = (int64_t)first_idx - read_a;
    if (ahead + (int64_t)nframes <= 0) { s_st.pkt_late++; return false; }
    if (ahead + (int64_t)nframes > AP_FUTURE_GUARD_FRAMES) { s_st.pkt_future++; return false; }

    const uint32_t groups = nslots / 4;
    uint32_t C = *src++;
    for (uint32_t f = 0; f < nframes; f++) {
        const int64_t a = (int64_t)first_idx + f;
        if (a < read_a) {                           // already read past: skip the frame, keep the carry
            s_st.frames_part_late++;
            src += groups * 3;
            C = src[-1];
            continue;
        }
        u32a_t *dst = (u32a_t *)(s_ring[(uint64_t)a & AP_RING_MASK] + ch0 * 3);
        for (uint32_t g = 0; g < groups; g++, dst += 3) {
            const uint32_t W1 = src[0], W2 = src[1], W3 = src[2];
            src += 3;
            dst[0] = ((W1 >> 8) & 0xff) | ((W1 & 0xff) << 8) | ((C >> 24) << 16) | (W2 << 24);
            dst[1] = (W1 >> 24) | ((W1 >> 8) & 0xff00) | ((W2 >> 24) << 16) | ((W2 << 8) & 0xff000000u);
            dst[2] = ((W2 >> 8) & 0xff) | ((W3 >> 8) & 0xff00) | ((W3 << 8) & 0xff0000) | (W3 << 24);
            C = W3;
        }
    }

    if (peaks) {                                    // from the ring (cached), never from the frame again
        for (uint32_t s = 0; s < nslots; s++) peaks[s] = 0;
        for (uint32_t f = 0; f < nframes; f++) {
            const int64_t a = (int64_t)first_idx + f;
            if (a < read_a) continue;
            const uint8_t *p = s_ring[(uint64_t)a & AP_RING_MASK] + ch0 * 3;
            for (uint32_t s = 0; s < nslots; s++, p += 3) {
                const int32_t v = (int32_t)(((uint32_t)p[2] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[0] << 8)) >> 8;
                const uint32_t m = (uint32_t)(v < 0 ? -v : v);
                if (m > peaks[s]) peaks[s] = m;
            }
        }
    }

    const uint64_t end = first_idx + nframes;
    if ((int64_t)end - (int64_t)s_rx_head > 0) s_rx_head = end;
    s_st.pkt_written++;
    return true;
}

void IRAM_ATTR jb_read(uint8_t *le24, uint32_t nframes, uint32_t *peaks)
{
    // Called from the audio task OR from the USB interrupt (never both at
    // once: audio_out.c hands over on the capture stream's state).
    portENTER_CRITICAL_SAFE(&s_mux);
    const int64_t from = s_play;
    const int64_t head = (int64_t)s_rx_head;
    s_play = from + nframes;                     // writers now skip this span
    if (head < from + (int64_t)nframes)
        s_st.frames_underrun += (uint32_t)(from + nframes - (head > from ? head : from));
    portEXIT_CRITICAL_SAFE(&s_mux);

    uint32_t done = 0;
    while (done < nframes) {
        uint32_t at = (uint32_t)((uint64_t)(from + done) & AP_RING_MASK);
        uint32_t run = AP_RING_FRAMES - at;
        if (run > nframes - done) run = nframes - done;
        memcpy(le24 + (size_t)done * FRAME_BYTES, s_ring[at], (size_t)run * FRAME_BYTES);
        memset(s_ring[at], 0, (size_t)run * FRAME_BYTES);
        done += run;
    }

    if (peaks) {
        const uint8_t *p = le24;
        for (uint32_t f = 0; f < nframes; f++) {
            for (int c = 0; c < AP_NCH; c++, p += 3) {
                int32_t v = (int32_t)((uint32_t)p[0] << 8 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 24) >> 8;
                uint32_t a = (uint32_t)(v < 0 ? -v : v);
                if (a > peaks[c]) peaks[c] = a;
            }
        }
    }
    if (s_mute) memset(le24, 0, (size_t)nframes * FRAME_BYTES);
}

void jb_get_stats(jb_stats_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_st;
    out->rx_head     = s_rx_head;
    out->playout_idx = (uint64_t)s_play;
    portEXIT_CRITICAL(&s_mux);
    out->level_frames = (int32_t)((int64_t)out->rx_head - (int64_t)out->playout_idx);
}
