#include "media_clock.h"
#include "rate.h"
#include "mclk_hw.h"
#include "jitterbuf.h"
#include "ptpv1.h"
#include "eth_ts.h"
#include "app_config.h"
#include "telem.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_attr.h"

static const char *TAG = "mclk";

mclk_state_t g_mclk;

static uint32_t s_latency_us = AP_LATENCY_US_DEFAULT;   // effective
static uint32_t s_cfg_us     = AP_LATENCY_US_DEFAULT;   // controller's setting
static uint32_t s_floor_us;                             // transmitters' demand

#include "nvs.h"
#define LAT_NVS_NS   "latency"
#define LAT_NVS_KEY  "us"

static uint32_t s_force_us;                            // bench override, 0 = off

static uint32_t effective_us(void)
{
    if (s_force_us) {
        uint32_t f = s_force_us;
        if (f < rate_get()->latency_min_us) f = rate_get()->latency_min_us;
        return f;
    }
    uint32_t us = s_cfg_us > s_floor_us ? s_cfg_us : s_floor_us;
    if (us < rate_get()->latency_min_us) us = rate_get()->latency_min_us;
    if (us > AP_LATENCY_US_MAX) us = AP_LATENCY_US_MAX;
    return us;
}
static uint32_t s_last_ptp_steps;

esp_err_t mclk_init(uint32_t dma_depth_frames)
{
    g_mclk.dma_depth_frames = dma_depth_frames;
    nvs_handle_t h; uint32_t v;
    if (nvs_open(LAT_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u32(h, LAT_NVS_KEY, &v) == ESP_OK && v) s_cfg_us = v;
        nvs_close(h);
    }
    s_latency_us = effective_us();
    g_mclk.latency_frames   = (uint32_t)((uint64_t)s_latency_us * rate_hz() / 1000000);

    return mclk_hw_init();
}

bool mclk_now_samples(uint64_t *out)
{
    eth_ts_time_t t;
    if (!g_ptpv1.have_master) return false;
    if (eth_ts_get_time(&t) != ESP_OK) return false;

    // AoIP's timestamp is (seconds, subsec_samples) on the SAME timeline PTP
    // carries, so the conversion is exact arithmetic, not an estimate.
    uint32_t hz = rate_hz();
    *out = (uint64_t)t.seconds * hz
         + (uint64_t)t.nanoseconds * hz / 1000000000ULL;
    return true;
}

static void apply_latency(void)
{
    uint32_t us = effective_us();
    if (us == s_latency_us) return;          // no re-anchor, no glitch
    s_latency_us = us;
    g_mclk.latency_frames = (uint32_t)((uint64_t)us * rate_hz() / 1000000);
    ESP_LOGI(TAG, "latency -> %u us (%u frames; configured %u, floor %u)",
             (unsigned)us, (unsigned)g_mclk.latency_frames,
             (unsigned)s_cfg_us, (unsigned)s_floor_us);
    mclk_anchor();
}

void mclk_set_latency_us(uint32_t us)
{
    if (us > AP_LATENCY_US_MAX) us = AP_LATENCY_US_MAX;
    if (us != s_cfg_us) {
        const bool mode_change = (us >= 1000) != (s_cfg_us >= 1000);    // transmit side: aoip_tx.h
        s_cfg_us = us;
        if (mode_change) { extern esp_err_t aoip_mdns_republish(void); aoip_mdns_republish(); }
        nvs_handle_t h;
        if (nvs_open(LAT_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_u32(h, LAT_NVS_KEY, us);
            nvs_commit(h);
            nvs_close(h);
        }
    }
    apply_latency();
}

void mclk_set_latency_floor_us(uint32_t us)
{
    s_floor_us = us;
    apply_latency();
}

uint32_t mclk_get_config_latency_us(void) { return s_cfg_us; }

void mclk_force_latency_us(uint32_t us)
{
    s_force_us = us;
    ESP_LOGW(TAG, "latency override %s %u us", us ? "ON" : "off", (unsigned)us);
    apply_latency();
}

uint32_t mclk_get_latency_us(void) { return s_latency_us; }

void mclk_anchor(void)
{
    uint64_t now;
    if (!jb_ready()) return;                  // ring still learning its buffers
    if (!mclk_now_samples(&now)) return;

    // jb_playout_idx() is the sample at the DAC now (the DMA plays the ring),
    // so dma_depth is 0 and the target is simply now - latency.
    uint64_t playout = now - g_mclk.latency_frames + g_mclk.dma_depth_frames;
    jb_reset(playout);

    g_mclk.integral = 0;
    g_mclk.anchored = true;
    g_mclk.anchors++;
    s_last_ptp_steps = g_ptpv1.step_count;
    ESP_LOGI(TAG, "anchor #%u at sample %llu (latency %u frames)",
             (unsigned)g_mclk.anchors, (unsigned long long)playout,
             (unsigned)g_mclk.latency_frames);
    telem_push(TELEM_T_MCLK, TELEM_F_ANCHOR, (int32_t)g_mclk.anchors, 0, 0, 0);
}

// Actuator = feed-forward (crystal error, from PTP) + slewed phase term.
static void apply(void)
{
    mclk_hw_set_ppb(g_mclk.ppb_ff + g_mclk.ppb_applied);
}

void mclk_arm(bool on)
{
    g_mclk.armed = on;
    if (!on) { g_mclk.ppb_applied = 0; apply(); }
    ESP_LOGI(TAG, "discipline %s", on ? "ARMED" : "disarmed");
}

bool mclk_is_armed(void) { return g_mclk.armed; }

#define MCLK_READ_MAX_US    100     // ~10 frames at 96 kHz, well inside the 32-frame band

void mclk_tick(void)
{

    if (!g_ptpv1.locked) {
        // PTP is the timeline. Without it the error term is meaningless, so
        // hold the last rate rather than servoing on noise.
        return;
    }

    // Feed-forward runs whether or not the phase loop is armed: disarmed now
    // means "rate-matched to the Leader, phase free", not "raw crystal".
    int32_t ff = g_ptpv1.rate_ppb;
    if (ff >  AP_MCLK_FF_PPB_MAX) ff =  AP_MCLK_FF_PPB_MAX;
    if (ff < -AP_MCLK_FF_PPB_MAX) ff = -AP_MCLK_FF_PPB_MAX;
    g_mclk.ppb_ff = ff;
    apply();

    // A PTP phase step moved absolute time out from under the anchor.
    if (g_ptpv1.step_count != s_last_ptp_steps) {
        ESP_LOGW(TAG, "PTP stepped (%u -> %u) -- re-anchoring",
                 (unsigned)s_last_ptp_steps, (unsigned)g_ptpv1.step_count);
        mclk_anchor();
        return;
    }

    if (!g_mclk.anchored) { mclk_anchor(); return; }

    // USB16: there is no converter clock to steer. The pump (audio_out.c)
    // hands the host exactly the frames the PTP timeline has passed, so the
    // playout position IS now - latency by construction; what remains here is
    // the anchor and the PTP-step handling above.
}

// ---------------------------------------------------------------------------
// FAST CLOCK for interrupt context (the USB packet hooks in audio_out.c).
//
// mclk_now_samples() reads the EMAC through the driver and is not for ISRs.
// Instead the audio task publishes, every 250 us, how far the PTP sample
// timeline is ahead of esp_timer; an ISR then needs only esp_timer_get_time().
// The two clocks run from the same crystal and differ by the PTP servo's
// correction (tens of ppm), so a 16-sample average of the offset tracks it
// with a fraction of a frame of error.
// ---------------------------------------------------------------------------
#include "freertos/FreeRTOS.h"
static portMUX_TYPE s_fast_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_fast_off_q8;       // (PTP samples - timer samples) << 8
static int64_t s_fast_pub_us;       // when it was last published
static bool    s_fast_have;
static int     s_fast_persist;      // consecutive readings that disagree with the offset
uint32_t g_mclk_fast_skips, g_mclk_fast_jumps; int32_t g_mclk_fast_last_jump;

static inline int64_t timer_samples_q8(int64_t t_us)
{
    const int64_t hz = rate_hz();
    return (t_us / 1000000) * hz * 256 + (t_us % 1000000) * hz * 256 / 1000000;
}

void mclk_fast_publish(void)
{
    // THE PAIR IS READ WITH INTERRUPTS MASKED (a few microseconds).
    //
    // It used to be read open and thrown away if anything got in between
    // (t1 - t0 > 8 us). The USB interrupt arrives every 125 us on the HOST's
    // clock and this runs every 250 us on ours: the two drift past each other
    // at tens of ppm, so when the interrupt landed on this spot it stayed there
    // for dozens of consecutive readings. All were discarded, after 5 ms the
    // clock was declared invalid, and the USB hooks then dropped every packet
    // for 1-15 ms -- in the beat rhythm of the two clocks, every ~4 s. It
    // looked exactly like a stalled USB endpoint and cost a long hunt
    // (2026-12-01). The read takes no lock (esp_eth_ioctl -> HAL registers).
    eth_ts_time_t t;
    if (!g_mclk.anchored || !g_ptpv1.have_master) return;
    static portMUX_TYPE pair_mux = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&pair_mux);
    const int64_t t0 = esp_timer_get_time();
    const esp_err_t rd = eth_ts_get_time(&t);
    const int64_t t1 = esp_timer_get_time();
    portEXIT_CRITICAL(&pair_mux);
    if (rd != ESP_OK) return;
    if (t1 - t0 > 20) { g_mclk_fast_skips++; return; }   // should not happen any more; counted
    const int64_t hz = rate_hz();
    const int64_t s_q8 = (int64_t)t.seconds * hz * 256 + (int64_t)t.nanoseconds * hz * 256 / 1000000000LL;
    const int64_t off = s_q8 - timer_samples_q8((t0 + t1) / 2);
    portENTER_CRITICAL(&s_fast_mux);
    int64_t d = off - s_fast_off_q8;
    if (!s_fast_have) {
        s_fast_off_q8 = off;
    } else if (d > 256 * 8 || d < -256 * 8) {
        // A jump. ONE such reading is not a moved timeline: the EMAC's seconds
        // and sub-seconds are read one after the other, and a read across the
        // second boundary comes back a whole second off. Taken at face value
        // it re-placed both USB directions and, 250 us later, put them back
        // (one disturbance in 5 minutes, both directions at once). Believe a
        // jump only when it is still there after 8 readings (2 ms).
        if (++s_fast_persist >= 8) {
            s_fast_off_q8 = off; s_fast_persist = 0;
            g_mclk_fast_jumps++; g_mclk_fast_last_jump = (int32_t)(d >> 8);
        } else {
            g_mclk_fast_skips++;
        }
        // keep the old offset alive meanwhile: fall through to the stamp below
    } else {
        s_fast_off_q8 += d / 16;
        s_fast_persist = 0;
    }
    s_fast_pub_us = t1;
    s_fast_have = true;
    portEXIT_CRITICAL(&s_fast_mux);
}

bool IRAM_ATTR mclk_fast_now_q8(int64_t *out)
{
    const int64_t t = esp_timer_get_time();
    portENTER_CRITICAL_SAFE(&s_fast_mux);
    const int64_t off = s_fast_off_q8, pub = s_fast_pub_us;
    const bool have = s_fast_have;
    portEXIT_CRITICAL_SAFE(&s_fast_mux);
    if (!have || t - pub > 100000) return false;     // nothing published for 100 ms: no timeline
                                                     // (the offset drifts ~4 us in that time; 5 ms was needlessly strict)
    *out = off + timer_samples_q8(t);
    return true;
}
