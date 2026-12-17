// USB side of the bridge: TinyUSB UAC2 glue and the pump.
//
// THE CLOCK. There is no converter and so no audio PLL. The device clock is
// the EMAC's PTP clock: every millisecond the pump asks "which sample is the
// network at now" (mclk_now_samples) and moves exactly the frames that have
// passed since it last asked. Both USB endpoints are asynchronous, so the host
// follows: capture by taking what it is given, playback through the feedback
// endpoint, which TinyUSB derives from the playback FIFO's level.
#include "audio_out.h"
#include "audio_format.h"
#include "usb_descriptors.h"
#include "app_config.h"
#include "rate.h"
#include "jitterbuf.h"
#include "media_clock.h"
#include "ptpv1.h"
#include "aoip_tx.h"

#include <string.h>
#include <stdio.h>
#include "esp_check.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_heap_caps.h"
#include "esp_private/usb_phy.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tusb.h"

_Static_assert(AUDIO_N_CH == AP_NCH, "USB and network channel counts differ");

static const char *TAG = "usb";
static void play_reset(void);
#define RHPORT_HS 1     /* P4: port 0 = OTG_FS, port 1 = OTG_HS (UTMI PHY) */

// The pump may be held off (flash writes, a long critical section). Up to
// this many frames it catches up in one block; beyond it, it re-places itself.
#define PUMP_MAX_FRAMES   (AP_RATE_MAX * 3 / 1000)     // 3 ms

static usb_phy_handle_t s_phy;
static volatile bool s_play_on, s_cap_on;

// Last host playback packet that carried audio (esp_timer us, low 32 bits).
// A host can open the playback stream and then send nothing (2026-12-17: the
// Mac after the board restarted under a running player). The flows were never
// started and the receivers re-requested them every few seconds without
// getting a packet; a host that goes quiet now gets silence, as when closed.
#define PLAY_QUIET_US     20000
static volatile uint32_t s_play_last_us;
static audio_usb_stats_t s_st;
static volatile uint32_t s_blocks;
static volatile uint32_t s_peak[AP_NCH];

uint32_t audio_out_dma_depth_frames(void) { return 0; }
uint32_t audio_out_blocks(void) { return s_blocks; }

void audio_out_take_peaks(uint32_t *out)
{
    for (int c = 0; c < AP_NCH; c++) { out[c] = s_peak[c] << 8; s_peak[c] = 0; }
}

void audio_out_get_usb_stats(audio_usb_stats_t *out)
{
    s_st.cap_on = s_cap_on; s_st.play_on = s_play_on;
    *out = s_st;
    s_st.pump_max_us = 0; s_st.tick_max_frames = 0; s_st.play_lvl_min = 9999; s_st.play_lvl_max = -9999; s_st.out_gap_max_us = 0; s_st.in_gap_max_us = 0; s_st.fb_gap_max_us = 0; memset(s_st.cap_sizes, 0, sizeof(s_st.cap_sizes));
}

/* ------------------------------------------------------- control requests */

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *req)
{
    const uint8_t entity = TU_U16_HIGH(req->wIndex);
    const uint8_t sel    = TU_U16_HIGH(req->wValue);
    if (entity != UAC2_ENT_CLOCK) return false;

    if (sel == AUDIO20_CS_CTRL_SAM_FREQ) {
        if (req->bRequest == AUDIO20_CS_REQ_CUR) {
            audio20_control_cur_4_t cur = { .bCur = (int32_t)rate_hz() };
            return tud_control_xfer(rhport, req, &cur, sizeof(cur));
        }
        if (req->bRequest == AUDIO20_CS_REQ_RANGE) {
            audio20_control_range_4_n_t(1) range = {
                .wNumSubRanges = tu_htole16(1),
                .subrange = { { .bMin = (int32_t)rate_hz(), .bMax = (int32_t)rate_hz(), .bRes = 0 } },
            };
            return tud_control_xfer(rhport, req, &range, sizeof(range));
        }
    }
    if (sel == AUDIO20_CS_CTRL_CLK_VALID && req->bRequest == AUDIO20_CS_REQ_CUR) {
        audio20_control_cur_1_t cur = { .bCur = 1 };
        return tud_control_xfer(rhport, req, &cur, sizeof(cur));
    }
    return false;
}

bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const *req, uint8_t *buf)
{
    (void)rhport;
    if (req->bRequest != AUDIO20_CS_REQ_CUR) return false;
    if (TU_U16_HIGH(req->wIndex) == UAC2_ENT_CLOCK &&
        TU_U16_HIGH(req->wValue) == AUDIO20_CS_CTRL_SAM_FREQ) {
        // The only rate we have is the network's.
        return (uint32_t)((audio20_control_cur_4_t *)buf)->bCur == rate_hz();
    }
    return false;
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *req)
{
    (void)rhport;
    const uint8_t itf = TU_U16_LOW(req->wIndex), alt = TU_U16_LOW(req->wValue);
    if (itf == UAC2_ITF_AS_OUT) { play_reset(); s_play_last_us = (uint32_t)esp_timer_get_time() - 1000000u; s_play_on = alt == 1; }
    if (itf == UAC2_ITF_AS_IN)  {
        s_cap_on  = alt == 1;
    }
    ESP_LOGI(TAG, "%s %s", itf == UAC2_ITF_AS_OUT ? "host playback (USB -> network)"
                                                  : "host capture (network -> USB)",
             alt ? "on" : "off");
    return true;
}

bool tud_audio_set_itf_close_ep_cb(uint8_t rhport, tusb_control_request_t const *req)
{
    (void)rhport;
    const uint8_t itf = TU_U16_LOW(req->wIndex);
    if (itf == UAC2_ITF_AS_OUT) { s_play_on = false; }
    if (itf == UAC2_ITF_AS_IN)  { s_cap_on = false; }
    return true;
}

void tud_audio_feedback_params_cb(uint8_t func_id, uint8_t alt_itf, audio_feedback_params_t *fb)
{
    (void)func_id; (void)alt_itf;
    fb->method      = AUDIO_FEEDBACK_METHOD_DISABLED;   // the direct path computes it: tud_audio_rx_packet_isr()
    fb->sample_freq = rate_hz();
}

void tud_mount_cb(void)
{
    s_st.mounted = true;
    s_st.high_speed = tud_speed_get() == TUSB_SPEED_HIGH;
    ESP_LOGI(TAG, "mounted at %s speed", s_st.high_speed ? "HIGH" : "FULL (too slow for 16 ch!)");
}
void tud_umount_cb(void) { s_st.mounted = false; s_play_on = s_cap_on = false; ESP_LOGI(TAG, "unmounted"); }

/* ------------------------------------------------------------------ pump */

static uint8_t *s_cap;     // scratch for the pump's discard read, PUMP_MAX_FRAMES frames

static int32_t s_last_bad_due;
static int s_bad;

// ---------------------------------------------------------------------------
// THE DIRECT PATH. No USB-side FIFO: each host packet is handled in the USB
// interrupt, on the PTP timeline (mclk_fast_now_q8).
//
//   playback  packet -> transmit ring at index Wh, which follows the clock.
//             level = Wh - now. It is the integral of (host rate - our rate),
//             so a PI regulator on it IS the feedback: no buffer to keep half
//             full, no rate measurement. Target 0: the newest frame written
//             is the one for "now". (The law is the FPGA version's:
//             ../FPGA/dante-usb/sims/sim_usb_servo.py.)
//   capture   packet <- receive ring at now - latency. 11, 12 or 13 frames
//             (nominal +-1, which is all UAC2 allows) by how far the clock
//             has moved past the read position.
//
// TinyUSB's FIFOs and its FIFO_COUNT feedback are not used while streaming
// (hooks: components/espressif__tinyusb audio_device.c, "N-Series USB16 PATCH").
// ---------------------------------------------------------------------------
static int64_t  s_wh;               // next transmit-ring index for host audio
static bool     s_wh_valid;
static int32_t  s_lvl_f_q8;         // filtered level, frames << 8
static int64_t  s_integ_q8;
static uint32_t s_out_pkts, s_in_pkts;

static inline uint32_t fb_nominal(void) { return (uint32_t)(((uint64_t)rate_hz() << 16) / 8000); }

static void play_reset(void)
{
    s_wh_valid = false; s_lvl_f_q8 = 0; s_integ_q8 = 0; s_out_pkts = 0;
    tud_audio_n_fb_set(0, fb_nominal());
}

// Feedback packets must leave once a millisecond (status line: gap, count, failures).
void IRAM_ATTR tud_audio_fb_sent_isr(uint8_t func_id, bool ok)
{
    (void)func_id;
    static int64_t last; const int64_t t = esp_timer_get_time();
    const uint32_t g = last ? (uint32_t)(t - last) : 0; last = t;
    if (s_play_on && g > s_st.fb_gap_max_us && g < 1000000) s_st.fb_gap_max_us = g;
    if (!ok) s_st.fb_failed++;
    s_st.fb_sent++;
}

bool IRAM_ATTR tud_audio_rx_packet_isr(uint8_t func_id, const uint8_t *buf, uint16_t nbytes)
{
    (void)func_id;
    if (!s_play_on) return true;
    const uint32_t nom = rate_hz() / 8000;
    const uint32_t n = nbytes / AUDIO_FRAME_BYTES;
    int64_t s_q8;
    if (!mclk_fast_now_q8(&s_q8)) {             // no timeline (PTP not up): drop, ask for nominal
        s_wh_valid = false;
        tud_audio_n_fb_set(0, fb_nominal());
        return true;
    }
    const int64_t S = s_q8 >> 8;
    {   // longest gap between two playback packets (status line)
        static int64_t last; const int64_t t = esp_timer_get_time();
        const uint32_t g = last ? (uint32_t)(t - last) : 0; last = t;
        if (g > s_st.out_gap_max_us && g < 1000000) s_st.out_gap_max_us = g;
    }
    if (!s_wh_valid || s_wh - S > 96 || S - s_wh > 96) {
        // First packet, or more than 1 ms off: place the stream on the clock.
        s_wh = S - n; s_wh_valid = true; s_lvl_f_q8 = 0; s_integ_q8 = 0;
        s_st.play_steps++;
    } else {
        // PACKETS THAT NEVER CAME. While the chip is stalled (a flash write
        // stops every interrupt that is not in IRAM, this one included) the
        // host's packets are lost without a trace: no zero-length packet, no
        // failed transfer. Without this the write head stayed where the last
        // packet left it, up to 48 frames behind the clock; the sender found
        // nothing written and sent silence until the feedback regulator had
        // pulled the level back -- ~200 ms of silence per 0.5 ms stall
        // (2026-12-09, patching in the controller). Leave the missing packets'
        // place empty instead, as for an empty packet below. Normal jitter
        // keeps the level within -2..+1 frames, far from 1.5 packets.
        const int64_t behind = S - (s_wh + (int64_t)n);
        if (behind > (int64_t)(nom + nom / 2)) {
            const int64_t k = (behind + nom / 2) / nom;
            s_wh += k * (int64_t)nom;
            s_st.play_underruns += (uint32_t)k;
        }
    }
    if (n) {
        aoip_tx_write_at(buf, n, s_wh);
        s_play_last_us = (uint32_t)esp_timer_get_time();
        s_wh += n;
        s_st.play_frames += n;
    } else {
        // A lost or empty packet: leave its place empty (the next write
        // zero-fills the gap) so what follows keeps its timing.
        s_wh += nom;
        s_st.play_underruns++;
    }

    const int32_t lvl_q8 = (int32_t)((s_wh << 8) - s_q8);
    s_lvl_f_q8 += (lvl_q8 - s_lvl_f_q8) >> 6;       // 8 ms: takes out interrupt jitter
    const int32_t lf = s_lvl_f_q8 >> 8;
    if (lf < s_st.play_lvl_min) s_st.play_lvl_min = lf;
    if (lf > s_st.play_lvl_max) s_st.play_lvl_max = lf;

    if ((++s_out_pkts & 7) == 0) {                  // once a millisecond, the feedback endpoint's interval
        const int32_t err = -s_lvl_f_q8;            // > 0: host is behind, ask for more
        if (err < 32 * 256 && err > -32 * 256) {
            s_integ_q8 += err;
            const int64_t lim = (int64_t)2048 << 15;
            if (s_integ_q8 > lim) s_integ_q8 = lim;
            if (s_integ_q8 < -lim) s_integ_q8 = -lim;
        }
        int32_t adj = ((err * 32) >> 8) + (int32_t)(s_integ_q8 >> 15);
        if (adj > 32768) adj = 32768;               // half a frame per microframe, inside UAC2's +-1
        if (adj < -32768) adj = -32768;
        s_st.fb_adj = adj;
        tud_audio_n_fb_set(0, (uint32_t)((int32_t)fb_nominal() + adj));
    }
    return true;
}

int IRAM_ATTR tud_audio_tx_packet_isr(uint8_t func_id, uint8_t *buf, uint16_t max)
{
    (void)func_id; (void)max;
    const uint32_t nom = rate_hz() / 8000;
    {   // longest gap between two capture packets (status line)
        static int64_t last; const int64_t t = esp_timer_get_time();
        const uint32_t g = last ? (uint32_t)(t - last) : 0; last = t;
        if (s_cap_on && g > s_st.in_gap_max_us && g < 1000000) s_st.in_gap_max_us = g;
    }
    if (!s_cap_on) return 0;
    int64_t s_q8;
    if (!g_mclk.anchored || !mclk_fast_now_q8(&s_q8)) {
        memset(buf, 0, nom * AUDIO_FRAME_BYTES);    // no timeline: silence at the nominal size
        return (int)(nom * AUDIO_FRAME_BYTES);
    }
    // Frames the clock has moved past the read position.
    int64_t d_q8 = s_q8 - (((int64_t)jb_playout_idx() + g_mclk.latency_frames) << 8);
    if (d_q8 > ((int64_t)nom + 48) * 256 || d_q8 < ((int64_t)nom - 48) * 256) {
        jb_step_playout((d_q8 >> 8) - (int64_t)nom);
        s_st.steps++;
        d_q8 = (int64_t)nom << 8;
    }
    uint32_t n = nom;
    if (d_q8 >= ((int64_t)nom << 8) + 384) n = nom + 1;         // 1.5 frames of hysteresis
    else if (d_q8 <= ((int64_t)nom << 8) - 384) n = nom - 1;
    s_st.cap_sizes[n - (nom - 1)]++;
    jb_read(buf, n, (++s_in_pkts & 15) == 0 ? (uint32_t *)s_peak : NULL);
    s_st.cap_frames += n;
    s_blocks++;
    return (int)(n * AUDIO_FRAME_BYTES);
}

// ONE STEP OF THE PUMP. Called by the audio task (aoip_tx.c) every 250 us,
// just before it sends. While the host streams, the USB interrupt moves the
// audio (above) and this only publishes the clock; with a direction idle it
// keeps that direction's ring on the timeline.
#define PUMP_HZ 4000

void audio_out_pump(void)
{
    static uint32_t tick;
    if (!s_cap) return;
    const uint32_t nominal = rate_hz() / PUMP_HZ;
    const int64_t t0 = esp_timer_get_time();
    if (++tick % (PUMP_HZ / AP_MCLK_UPDATE_HZ) == 0) mclk_tick();   // anchor, PTP steps

    mclk_fast_publish();                        // the interrupt hooks' clock
    uint64_t now = 0;
    const bool have_now = g_mclk.anchored && mclk_now_samples(&now);
    s_st.clk_us_sum += (uint32_t)(esp_timer_get_time() - t0);

    // Host not capturing: read (and discard) so the ring's position stays at now - latency.
    if (!s_cap_on && have_now) {
        int64_t due = (int64_t)(now - g_mclk.latency_frames) - (int64_t)jb_playout_idx();
        if (due < 0 || due > PUMP_MAX_FRAMES) {
            // One wild reading is a glitch in reading the clock; only when it
            // PERSISTS is the read position put back where it belongs.
            if (++s_bad < 4) {
                s_st.glitches++;
            } else {
                jb_step_playout(due - (int64_t)nominal);
                s_st.steps++;
                s_bad = 0;
            }
            s_last_bad_due = (int32_t)due;
            due = nominal;
        } else {
            s_bad = 0;
        }
        if (due > (int64_t)s_st.tick_max_frames) s_st.tick_max_frames = (uint32_t)due;
        if (due) jb_read(s_cap, (uint32_t)due, (tick & 31) == 0 ? (uint32_t *)s_peak : NULL);
    }

    // Host not playing, or playing but sending no audio: the flows carry silence.
    const bool host_quiet = !s_play_on ||
        (uint32_t)esp_timer_get_time() - s_play_last_us > PLAY_QUIET_US;
    if (host_quiet && have_now) aoip_tx_silence_to(now);

    const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
    if (dt > s_st.pump_max_us) s_st.pump_max_us = dt;
}

static void tusb_task(void *arg)
{
    (void)arg;
    const tusb_rhport_init_t rh = { .role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_HIGH };
    tusb_rhport_init(RHPORT_HS, &rh);
    for (;;) tud_task();
}

esp_err_t audio_out_init(void)
{
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_ETH);
    usb_desc_set_serial(mac);

    usb_phy_config_t phy = {
        .controller = USB_PHY_CTRL_OTG, .target = USB_PHY_TARGET_UTMI,
        .otg_mode = USB_OTG_MODE_DEVICE, .otg_speed = USB_PHY_SPEED_HIGH,
    };
    ESP_RETURN_ON_ERROR(usb_new_phy(&phy, &s_phy), TAG, "usb_new_phy");
    BaseType_t ok = xTaskCreatePinnedToCore(tusb_task, "tusb", 4096, NULL, 21, NULL, AP_CORE_CONTROL);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t audio_out_start(void)
{
    s_cap  = heap_caps_calloc(1, PUMP_MAX_FRAMES * AUDIO_FRAME_BYTES, MALLOC_CAP_INTERNAL);
    if (!s_cap) return ESP_ERR_NO_MEM;
    // The pump itself runs in the audio task: aoip_tx_start().
    BaseType_t ok = pdPASS;
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
