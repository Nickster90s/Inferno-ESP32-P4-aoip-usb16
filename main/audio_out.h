// The audio "output" of this device is the USB host: a 16-in / 16-out UAC2
// interface, and the pump that moves audio between it and the network on the
// PTP timeline.
//
//   network -> jitter ring -> pump -> USB capture endpoint  (host records)
//   USB playback endpoint  -> pump -> [transmit ring]       (host plays)

#ifndef AUDIO_OUT_H
#define AUDIO_OUT_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

esp_err_t audio_out_init(void);     // USB PHY + TinyUSB
esp_err_t audio_out_start(void);    // the pump's buffers
void      audio_out_pump(void);     // one 250 us step; called by the audio task (aoip_tx.c)

uint32_t audio_out_dma_depth_frames(void);   // 0: nothing between ring and host
uint32_t audio_out_blocks(void);             // pump ticks

// Peak |sample| per channel handed to the host since the last call,
// 32-bit full scale 2^31.
void audio_out_take_peaks(uint32_t *out);          // AP_NCH entries

typedef struct {
    bool     mounted, high_speed, cap_on, play_on;
    uint32_t cap_frames, play_frames;      // to / from the host
    uint32_t cap_overruns;                 // host not reading: frames dropped
    uint32_t play_underruns;               // host not sending enough
    uint32_t steps;                        // pump re-placed on the timeline
    uint32_t glitches;                     // single wild clock readings ignored
    uint32_t clk_us_sum;                   // time spent reading the PTP clock
    uint32_t pump_max_us;                  // worst tick since the last call
    int32_t  play_lvl_min, play_lvl_max;   // filtered (write head - clock), frames; regulated to 0
    int32_t  fb_adj;                       // feedback offset from nominal, 16.16 frames per microframe
    uint32_t fb_gap_max_us, fb_sent, fb_failed; // feedback packets: longest gap, count, failed
    uint32_t out_kicks;                    // playback endpoint re-aligned by the watchdog
    uint32_t in_gap_max_us;                // the same for capture packets
    uint32_t out_gap_max_us;               // longest time between two playback packet interrupts
    uint32_t play_steps;                   // playback re-placed on the clock
    uint32_t cap_sizes[3];                 // capture packets of nominal-1 / nominal / nominal+1 frames
    uint32_t tick_max_frames;              // largest block moved since last call
} audio_usb_stats_t;
void audio_out_get_usb_stats(audio_usb_stats_t *out);

#endif // AUDIO_OUT_H
