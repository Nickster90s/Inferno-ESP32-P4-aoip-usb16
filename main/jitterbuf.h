// Timestamp-indexed jitter buffer, read by the USB pump.
//
// One ring, shared by every flow, addressed by ABSOLUTE AoIP sample index. A
// packet is written straight to the slot of its timestamp; the pump
// (audio_out.c) takes the frames the PTP timeline has passed (now - latency),
// hands them to the host's capture endpoint and zeroes them, so an unwritten
// slot reads as silence and old audio can never come round again.
//
// Samples are stored as the USB side wants them (24 bit, little endian,
// packed), so the pump's read is a copy.

#ifndef JITTERBUF_H
#define JITTERBUF_H

#include <stdint.h>
#include <stdbool.h>
#include "app_config.h"

typedef struct {
    uint64_t rx_head;          // highest (timestamp + fpp) written, absolute
    uint64_t playout_idx;      // absolute sample at the DAC now (estimate)
    uint32_t pkt_written;
    uint32_t frames_part_late; // frames of an otherwise accepted packet that were already past
    uint32_t pkt_late;         // arrived after the DMA had passed -- dropped
    uint32_t pkt_future;       // timestamp beyond the guard -- dropped
    uint32_t pkt_malformed;
    uint32_t frames_underrun;  // played with nothing written (silence)
    uint32_t playout_steps;    // servo gave up and stepped the mapping
    int32_t  level_frames;     // rx_head - playout_idx, last observed
    uint32_t isr_gaps;         // TX interrupts that skipped a descriptor
} jb_stats_t;

void jb_init(void);

bool jb_ready(void);                     // always true here (no DMA to learn)

// The pump: copy `nframes` frames from the playout position into `le24`
// (nframes * AP_NCH * 3 bytes), zero them in the ring and advance. `peaks`
// (AP_NCH entries, 24-bit magnitude) is raised to the block's peak if not NULL.
void jb_read(uint8_t *le24, uint32_t nframes, uint32_t *peaks);

// Map the timeline so that `playout_idx` is at the DAC now, and clear the
// ring. Called on (re)anchor only.
void jb_reset(uint64_t playout_idx);

// Write one packet's worth of audio.
//
//   first_idx   absolute sample index of the OLDEST frame in the packet
//   nframes     frames in the packet (fpp)
//   nslots      channels interleaved per frame on the wire
//   slot_to_ch  slot -> local channel, or -1 to discard that slot
//   be24        pointer to nframes * nslots * 3 bytes
//
// Returns true if the packet landed, false if it was dropped (late/future).
bool jb_write(uint64_t first_idx, uint32_t nframes,
              uint32_t nslots, const int8_t *slot_to_ch, const uint8_t *be24);

int64_t jb_play_peek(void);                // the same, without a lock (one writer)

// Word-wise write straight from the Ethernet DMA buffer; see jitterbuf.c for
// the conditions (nslots % 4 == 0 consecutive channels from ch0, ch0 % 4 == 0).
bool jb_write_be24_words(uint64_t first_idx, uint32_t nframes, uint32_t nslots, uint32_t ch0,
                         const volatile uint32_t *src, uint32_t *peaks);

uint64_t jb_playout_idx(void);           // absolute sample at the DAC now
uint64_t jb_rx_head(void);
void     jb_step_playout(int64_t delta_frames);

void jb_get_stats(jb_stats_t *out);

// Output gain, -60..+4 dB, saturating; stored in NVS (telemetry "G<dB>",
// web page). Mute is not stored.
#define JB_GAIN_MIN_DB (-60)
#define JB_GAIN_MAX_DB 4
void jb_set_gain_db(int db);
int  jb_get_gain_db(void);
void jb_set_mute(bool on);
bool jb_get_mute(void);
uint32_t jb_take_isr_max_us(void);       // longest TX interrupt since last call

#endif // JITTERBUF_H
