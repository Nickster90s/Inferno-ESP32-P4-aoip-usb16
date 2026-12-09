#include "jitterbuf.h"
#include "aoip_wire.h"
#include "rate.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <assert.h>
#include "esp_heap_caps.h"
#include "esp_attr.h"

#define FRAME_BYTES (AP_NCH * 4)          // S32_LE, as the USB side wants it

// 2048 frames x 16 ch x 4 bytes = 128 KiB of internal SRAM.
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
              uint32_t nslots, const int8_t *slot_to_ch, const uint8_t *be, uint32_t bps)
{
    if (nframes == 0 || nslots == 0 || (bps != 3 && bps != 4)) { s_st.pkt_malformed++; return false; }
    if (!s_anchored) return false;

    // No lock on the per-packet path (24000/s): the pump is the only writer of
    // s_play, so read it until two readings agree.
    int64_t read_a;
    do { read_a = s_play; } while (read_a != s_play);

    // Signed difference of two 64-bit indices, never a plain unsigned subtract.
    int64_t ahead = (int64_t)first_idx - read_a;
    if (ahead + (int64_t)nframes <= 0) { s_st.pkt_late++; return false; }
    if (ahead + (int64_t)nframes > AP_FUTURE_GUARD_FRAMES) { s_st.pkt_future++; return false; }

    const uint8_t *src = be;
    for (uint32_t f = 0; f < nframes; f++, src += nslots * bps) {
        int64_t a = (int64_t)first_idx + f;
        if (a < read_a) { s_st.frames_part_late++; continue; }   // partially late: keep the rest
        uint32_t *row = (uint32_t *)s_ring[(uint64_t)a & AP_RING_MASK];
        const uint8_t *p = src;
        for (uint32_t s = 0; s < nslots; s++, p += bps) {
            int8_t ch = slot_to_ch[s];
            if (ch >= 0 && ch < AP_NCH)
                // wire: big endian, 24 or 32 bit; ring: S32_LE (PCM 24 -> low byte 0)
                row[ch] = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 |
                          (bps == 4 ? p[3] : 0);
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
// each word is read exactly once and never copied first. The ring (USB) is
// S32_LE, one word per channel, so any destination channel is word aligned.
//
// PCM 24 (`jb_write_be24_words`): 4 samples = 12 wire bytes = 3 loads, for a
// flow whose slots are `nslots` (a multiple of 4) CONSECUTIVE channels from
// `ch0`. With C the carry word (its top byte = b0):
//
//     wire   b0 b1 b2 | b3 b4 b5 | b6 b7 b8 | b9 b10 b11     W1 = b1..b4, W2 = b5..b8, W3 = b9..b11 + next b0
//     ring   (b0 b1 b2 0) (b3 b4 b5 0) (b6 b7 b8 0) (b9 b10 b11 0)   as 32-bit values, MSB first
//
// PCM 32 (`jb_write_be32_words`): one load per sample, any number of
// consecutive channels: sample = top byte of the carry + the low three bytes
// of the next word.
//
// `peaks` (may be NULL): max |sample| per slot of this packet, 24-bit.
static void peaks_from_ring(uint64_t first_idx, uint32_t nframes, int64_t read_a,
                            uint32_t nslots, uint32_t ch0, uint32_t *peaks)
{
    for (uint32_t s = 0; s < nslots; s++) peaks[s] = 0;
    for (uint32_t f = 0; f < nframes; f++) {         // from the ring (cached), never from the frame again
        const int64_t a = (int64_t)first_idx + f;
        if (a < read_a) continue;
        const int32_t *p = (const int32_t *)s_ring[(uint64_t)a & AP_RING_MASK] + ch0;
        for (uint32_t s = 0; s < nslots; s++) {
            const int32_t v = p[s] >> 8;
            const uint32_t m = (uint32_t)(v < 0 ? -v : v);
            if (m > peaks[s]) peaks[s] = m;
        }
    }
}

bool jb_write_be24_words(uint64_t first_idx, uint32_t nframes, uint32_t nslots, uint32_t ch0,
                         const volatile uint32_t *src, uint32_t *peaks)
{
    if (!s_anchored || ch0 + nslots > AP_NCH) return false;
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
        uint32_t *dst = (uint32_t *)s_ring[(uint64_t)a & AP_RING_MASK] + ch0;
        for (uint32_t g = 0; g < groups; g++, dst += 4) {
            const uint32_t W1 = src[0], W2 = src[1], W3 = src[2];
            src += 3;
            dst[0] = (C >> 24) << 24 | (W1 & 0xff) << 16 | (W1 & 0xff00);
            dst[1] = (W1 >> 16 & 0xff) << 24 | (W1 >> 24) << 16 | (W2 & 0xff) << 8;
            dst[2] = (W2 >> 8 & 0xff) << 24 | (W2 >> 16 & 0xff) << 16 | (W2 >> 24) << 8;
            dst[3] = (W3 & 0xff) << 24 | (W3 >> 8 & 0xff) << 16 | (W3 >> 16 & 0xff) << 8;
            C = W3;
        }
    }

    if (peaks) peaks_from_ring(first_idx, nframes, read_a, nslots, ch0, peaks);
    const uint64_t end = first_idx + nframes;
    if ((int64_t)end - (int64_t)s_rx_head > 0) s_rx_head = end;
    s_st.pkt_written++;
    return true;
}

bool jb_write_be32_words(uint64_t first_idx, uint32_t nframes, uint32_t nslots, uint32_t ch0,
                         const volatile uint32_t *src, uint32_t *peaks)
{
    if (!s_anchored || ch0 + nslots > AP_NCH) return false;
    const int64_t read_a = jb_play_peek();
    const int64_t ahead = (int64_t)first_idx - read_a;
    if (ahead + (int64_t)nframes <= 0) { s_st.pkt_late++; return false; }
    if (ahead + (int64_t)nframes > AP_FUTURE_GUARD_FRAMES) { s_st.pkt_future++; return false; }

    uint32_t C = *src++;
    for (uint32_t f = 0; f < nframes; f++) {
        const int64_t a = (int64_t)first_idx + f;
        if (a < read_a) {
            s_st.frames_part_late++;
            src += nslots;
            C = src[-1];
            continue;
        }
        uint32_t *dst = (uint32_t *)s_ring[(uint64_t)a & AP_RING_MASK] + ch0;
        for (uint32_t s = 0; s < nslots; s++) {
            const uint32_t W = *src++;              // W = b1 b2 b3 | next b0
            dst[s] = (C >> 24) << 24 | (W & 0xff) << 16 | (W & 0xff00) | (W >> 16 & 0xff);
            C = W;
        }
    }

    if (peaks) peaks_from_ring(first_idx, nframes, read_a, nslots, ch0, peaks);
    const uint64_t end = first_idx + nframes;
    if ((int64_t)end - (int64_t)s_rx_head > 0) s_rx_head = end;
    s_st.pkt_written++;
    return true;
}

void IRAM_ATTR jb_read(uint8_t *le32, uint32_t nframes, uint32_t *peaks)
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
        memcpy(le32 + (size_t)done * FRAME_BYTES, s_ring[at], (size_t)run * FRAME_BYTES);
        memset(s_ring[at], 0, (size_t)run * FRAME_BYTES);
        done += run;
    }

    if (peaks) {
        const int32_t *p = (const int32_t *)le32;
        for (uint32_t f = 0; f < nframes; f++) {
            for (int c = 0; c < AP_NCH; c++, p++) {
                int32_t v = *p >> 8;
                uint32_t a = (uint32_t)(v < 0 ? -v : v);
                if (a > peaks[c]) peaks[c] = a;
            }
        }
    }
    if (s_mute) memset(le32, 0, (size_t)nframes * FRAME_BYTES);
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
