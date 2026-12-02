/* Stream format for the 16x16 feasibility spike. Free of IDF includes:
 * tusb_config.h pulls this into every TinyUSB translation unit. */
#pragma once

#define AUDIO_N_CH              16
#define AUDIO_BYTES_PER_SAMPLE  3            /* 24 bit packed, like the AoIP wire */
#define AUDIO_FRAME_BYTES       (AUDIO_N_CH * AUDIO_BYTES_PER_SAMPLE)   /* 48 */

#define AUDIO_RATE_48K          48000
#define AUDIO_RATE_96K          96000
#define AUDIO_RATE_MAX          AUDIO_RATE_96K
#define AUDIO_RATE_DEFAULT      AUDIO_RATE_48K

/* High speed: one packet per 125 us microframe. 96k -> 12 frames, +1 spare. */
#define AUDIO_EP_SZ_MAX         (((AUDIO_RATE_MAX / 8000) + 1) * AUDIO_FRAME_BYTES)   /* 624 */

/* TinyUSB's software FIFOs are NOT used while streaming (the direct path in
 * audio_out.c handles each packet in the USB interrupt). The class still wants
 * them at least one packet long. Keep any FIFO below 32768 bytes: TinyUSB's
 * indices are 16-bit and a larger one silently accepts nothing. */
#define AUDIO_SW_BUF_SZ         (2 * AUDIO_EP_SZ_MAX)
