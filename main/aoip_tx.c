#include "aoip_tx.h"
#include "aoip_wire.h"
#include "rate.h"
#include "eth_ts.h"
#include "media_clock.h"
#include "audio_out.h"

#include <string.h>
#include <stdio.h>
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "driver/gptimer.h"
#include "esp_private/crosscore_int.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/etharp.h"
#include "lwip/netif.h"
#include "lwip/sockets.h"

static const char *TAG = "aoip_tx";

// ---------------------------------------------------------------------------
// Transmit ring: wire order (big endian, PCM 24 = 3 bytes or PCM 32 = 4 bytes
// per sample: s_bps, fixed per boot), AP_NTX channels per frame, addressed by
// absolute sample index like the receive ring. Rows are sized for PCM 32;
// PCM 24 uses the first 3/4 of each. The host side is S32_LE.
// ---------------------------------------------------------------------------
// 512 frames: 5.3 ms at 96 kHz, against TX_DELAY + lead + one packet (< 1 ms).
// It was 1024 x 48 bytes; at 1024 x 64 (PCM 32 rows) the allocation failed
// at boot next to the 128 KiB S32 receive ring (1.2.0, ESP_ERR_NO_MEM in
// aoip_tx_start, rolled back). 512 x 64 = 32 KiB.
#define TXR_FRAMES   512
#define TXR_MASK     (TXR_FRAMES - 1)
#define FRAME_BYTES  (AP_NTX * 4)
#define USB_FRAME_BYTES (AP_NTX * 4)            // S32_LE from the host

static uint32_t s_bps = 3;                      // rate_enc_bytes(), latched in aoip_tx_start()

// One host frame (S32_LE) into a ring row, in wire order.
static inline void IRAM_ATTR put_row(uint8_t *row, const uint8_t *s)
{
    if (s_bps == 4) {
        uint32_t *r = (uint32_t *)row; const uint32_t *v = (const uint32_t *)s;
        for (int c = 0; c < AP_NTX; c++) r[c] = __builtin_bswap32(v[c]);
    } else {
        for (int c = 0; c < AP_NTX; c++, s += 4, row += 3) { row[0] = s[3]; row[1] = s[2]; row[2] = s[1]; }
    }
}

static uint8_t (*s_ring)[FRAME_BYTES];
static volatile int64_t s_w;                    // next index the pump writes; one writer
static bool s_have_w;
static uint32_t s_ring_jumps;                  // blocks that did not continue the previous one

// HOW FAR BEHIND THE CLOCK THE DATA IS. The pump delivers a quarter
// millisecond of host audio at a time, so the sample for "now" does not exist
// yet; a packet stamped T carries the frame the pump filed under T - TX_DELAY:
// half a millisecond (it must exceed the send lead plus the time the pump
// itself takes, ~0.1 ms). The receiver never sees this, the
// delay is simply part of this device. (It was 2 ms while the pump was a
// separate 1 ms task.)
static uint32_t tx_delay_frames(void) { return rate_hz() * 5 / 8000; }   // 0.625 ms: send lead (0.25) + one USB packet (0.125) + 0.25 for a late USB interrupt

// What our channel records advertise. A receiver plays at max(its own
// setting, this), so this is the floor we impose: a Prodigy set to 0.5 ms ran
// our flows at 1 ms while this said 1 ms. Our packets reach it within ~0.4 ms
// of their timestamp (fpp 16 = 0.17 ms + up to 0.25 ms of sender period) --
// but about once in five minutes the audio task is held off ~0.5 ms and a
// packet arrives at ~0.6-0.8 ms. At 0.5 ms the Prodigy then drops 1-2 packets
// per flow; 0.75 ms covers it. Lower this only after that hold-off is found.
// Two modes, chosen by the device latency setting (aoip_tx.h).
static bool mode_1ms(void) { return mclk_get_config_latency_us() >= 1000; }
uint32_t aoip_tx_max_unicast(void) { return mode_1ms() ? AP_TX_MAX_UNICAST : 4; }
uint32_t aoip_tx_latency_ns(void) { return mode_1ms() ? 1000000 : 500000; }
// Largest packet we offer: 167 us (8 frames at 48k, 16 at 96k), or 0.5 ms in
// the 1 ms mode (24 / 48): 2000 packets/s per flow, so 16 flows fit.
// PCM 32: 8 channels x 48 frames x 4 bytes = 1536 does not fit one Ethernet
// frame, so the 1 ms mode offers 1/3000 s (32 frames at 96k, 1024 bytes).
uint16_t aoip_tx_fpp_max(void)
{
    if (!mode_1ms()) return (uint16_t)(rate_hz() / 6000);
    return (uint16_t)(rate_hz() / (rate_enc_bytes() == 4 ? 3000 : 2000));
}
// Largest audio payload in one packet (an Ethernet frame carries 1500 bytes of IP).
#define TX_PAYLOAD_MAX  (1500 - 20 - 8 - AOIP_AUDIO_HDR_LEN)
// Multicast flows always use the small packet, so a receiver at 0.5 ms can use them.
static uint16_t mcast_fpp(void) { return (uint16_t)(rate_hz() / 6000); }
void aoip_tx_channel_name(uint16_t ch1, char *out, uint32_t cap) { snprintf(out, cap, "%02u", (unsigned)ch1); }

void aoip_tx_write(const uint8_t *le32, uint32_t nframes, uint64_t now)
{
    if (!s_ring) return;
    // These frames are the ones that END at `now`. In steady state that is
    // exactly where the last block stopped. After a hiccup it is not, and the
    // index must follow the clock, not the count of frames written: the first
    // version only added nframes, fell 9 ms behind after one late tick and
    // then sent silence for good ("not written yet") while every counter
    // looked healthy.
    int64_t w = s_w;
    const int64_t start = (int64_t)now - (int64_t)nframes;
    if (!s_have_w) { w = start; s_have_w = true; }
    if (start != w) {
        const int64_t gap = start - w;
        if (gap > 0 && gap < TXR_FRAMES)
            for (int64_t i = w; i < start; i++) memset(s_ring[(uint64_t)i & TXR_MASK], 0, FRAME_BYTES);
        s_ring_jumps++;
        w = start;
    }
    for (uint32_t f = 0; f < nframes; f++) {
        uint8_t *row = s_ring[(uint64_t)(w + f) & TXR_MASK];
        if (!le32) { memset(row, 0, FRAME_BYTES); continue; }
        put_row(row, le32 + (size_t)f * USB_FRAME_BYTES);
    }
    s_w = w + nframes;
}

// Host not playing: the flows carry silence. Zero everything up to `now`.
void aoip_tx_silence_to(uint64_t now)
{
    if (!s_ring) return;
    int64_t w = s_w;
    if (!s_have_w || (int64_t)now - w > TXR_FRAMES || (int64_t)now < w - TXR_FRAMES) { w = (int64_t)now - 64; s_have_w = true; }
    for (; w < (int64_t)now; w++) memset(s_ring[(uint64_t)w & TXR_MASK], 0, FRAME_BYTES);
    s_w = w;
}

static volatile uint16_t s_tx_peak[AP_NTX];

// The same, at an index the caller supplies: the USB packet hook files each
// host packet where the PTP timeline says it belongs (audio_out.c). ISR context.
void IRAM_ATTR aoip_tx_write_at(const uint8_t *le32, uint32_t nframes, int64_t idx)
{
    if (!s_ring) return;
    int64_t w = s_w;
    if (!s_have_w) { w = idx; s_have_w = true; }
    if (idx != w) {
        const int64_t gap = idx - w;
        if (gap > 0 && gap < TXR_FRAMES)
            for (int64_t i = w; i < idx; i++) memset(s_ring[(uint64_t)i & TXR_MASK], 0, FRAME_BYTES);
        s_ring_jumps++;
    }
    for (uint32_t f = 0; f < nframes; f++) {
        put_row(s_ring[(uint64_t)(idx + f) & TXR_MASK], le32 + (size_t)f * USB_FRAME_BYTES);
    }
    s_w = idx + nframes;

    // Meters for the heartbeat: one packet in sixteen (a meter does not need
    // every sample), top 16 bits of each channel.
    static uint32_t n;
    if ((++n & 15) == 0) {
        for (uint32_t f = 0; f < nframes; f++) {
            const uint8_t *s = le32 + (size_t)f * USB_FRAME_BYTES;
            for (int c = 0; c < AP_NTX; c++, s += 4) {
                const int32_t v = (int16_t)((uint16_t)s[3] << 8 | s[2]);
                const uint16_t m = (uint16_t)(v < 0 ? (v == -32768 ? 32767 : -v) : v);
                if (m > s_tx_peak[c]) s_tx_peak[c] = m;
            }
        }
    }
}

// Peak per transmit channel since the last call, as a 24-bit magnitude.
void aoip_tx_take_peaks_hb(uint32_t out[AP_NTX])
{
    for (int c = 0; c < AP_NTX; c++) { out[c] = (uint32_t)s_tx_peak[c] << 8; s_tx_peak[c] = 0; }
}

// ---------------------------------------------------------------------------
// Flows
// ---------------------------------------------------------------------------
#define HDR_LEN (14 + 20 + 8 + AOIP_AUDIO_HDR_LEN)

#define TXRUN_ZERO 0x80000000u

typedef struct {
    volatile bool in_use, live;                 // live: MAC known, header built
    bool     mcast;                             // a multicast flow: no receiver, never expires
    uint16_t bundle;                            // ... and its id
    uint32_t peer_ip, dst_ip;                   // host order
    uint16_t dst_port, cookie;
    uint8_t  nslots, ch[AP_MAX_CH_PER_FLOW];    // 1-based tx channel per slot, 0 = silence
    // The same as runs of consecutive channels, for the packet builder: one
    // memcpy per run and frame instead of a byte loop with a branch per slot.
    // One word each, so a remap from the control task can never be read torn:
    // length | offset in the packet's frame << 8 | offset in the ring row << 16,
    // TXRUN_ZERO for slots that carry silence.
    volatile uint32_t run[AP_MAX_CH_PER_FLOW];
    volatile uint8_t  nruns;
    uint16_t fpp, pay_len;
    uint8_t  hdr[HDR_LEN];
    bool     started;
    int64_t  next_ts;                           // timestamp of the next packet
    uint32_t sec, sub;                          // the same, as it goes on the wire
    int64_t  last_seen_us;
    uint32_t packets, errors;
} tx_flow_t;

static tx_flow_t s_flow[AP_TX_MAX_FLOWS];
static aoip_tx_stats_t s_st;
static TaskHandle_t s_tx_task;
static volatile int32_t s_lead_frames;        // see tx_task; bench-settable (telemetry "T<us>")

void aoip_tx_set_lead_us(uint32_t us)
{
    uint32_t max_us = 300;                      // beyond TX_DELAY minus the pump's run time every packet is silence
    if (us > max_us) us = max_us;
    s_lead_frames = (int32_t)((uint64_t)us * rate_hz() / 1000000);
}
uint32_t aoip_tx_get_lead_us(void) { return (uint32_t)((uint64_t)s_lead_frames * 1000000 / rate_hz()); }
static uint16_t s_cookie;

int aoip_tx_describe(char *out, int cap)
{
    int o = 0;
    for (int i = 0; i < AP_TX_MAX_FLOWS && o < cap - 60; i++) {
        const tx_flow_t *f = &s_flow[i];
        if (!f->in_use) continue;
        o += snprintf(out + o, cap - o, "[%d:%s ch%u.. x%u fpp%u ->:%u sent %u err %u] ", i, f->mcast ? "mcast" : f->live ? "live" : "arp",
                      f->ch[0], f->nslots, f->fpp, f->dst_port, (unsigned)f->packets, (unsigned)f->errors);
    }
    if (!o && cap) out[0] = 0;
    return o;
}

// RESCUE / STALL DIAGNOSTICS (aoip_tx_stall_report). At every rescue the
// interrupt notes which task core 1 is running (the one holding the sender
// off) and how many rescues came in a row; the sender notes every wake gap
// over 1 ms with its time. Printed and cleared by the status task.
#define RESC_SLOTS 6
static TaskHandle_t s_resc_task[RESC_SLOTS];
static uint32_t     s_resc_n[RESC_SLOTS], s_resc_other;
static uint32_t     s_resc_run, s_resc_run_max;
static int64_t      s_resc_first_t, s_resc_last_t;
#define GAP_LOG 8
static struct { uint32_t t_ms, gap_us; } s_gap_log[GAP_LOG];
static volatile uint32_t s_gap_n;

int aoip_tx_stall_report(char *out, int cap)
{
    int o = 0;
    static uint32_t gap_seen;
    const uint32_t gn = s_gap_n;
    if (gap_seen + GAP_LOG < gn) { o += snprintf(out + o, cap - o, "(%u gaps lost) ", (unsigned)(gn - GAP_LOG - gap_seen)); gap_seen = gn - GAP_LOG; }
    for (; gap_seen < gn && o < cap - 32; gap_seen++)
        o += snprintf(out + o, cap - o, "gap %u us @%u ms; ", (unsigned)s_gap_log[gap_seen % GAP_LOG].gap_us,
                      (unsigned)s_gap_log[gap_seen % GAP_LOG].t_ms);
    if (s_resc_first_t) {
        o += snprintf(out + o, cap - o, "rescues %u..%u ms, run max %u:", (unsigned)(s_resc_first_t / 1000),
                      (unsigned)(s_resc_last_t / 1000), (unsigned)s_resc_run_max);
        for (int i = 0; i < RESC_SLOTS && s_resc_task[i] && o < cap - 24; i++)
            o += snprintf(out + o, cap - o, " %s %u", pcTaskGetName(s_resc_task[i]), (unsigned)s_resc_n[i]);
        if (s_resc_other) o += snprintf(out + o, cap - o, " other %u", (unsigned)s_resc_other);
        for (int i = 0; i < RESC_SLOTS; i++) { s_resc_task[i] = NULL; s_resc_n[i] = 0; }
        s_resc_other = 0; s_resc_run_max = 0; s_resc_first_t = 0;
    }
    return o;
}

void aoip_tx_get_stats(aoip_tx_stats_t *out)
{
    *out = s_st;
    uint32_t n = 0;
    for (int i = 0; i < AP_TX_MAX_FLOWS; i++) if (s_flow[i].in_use && s_flow[i].live) n++;
    out->flows = n;
    out->ring_jumps = s_ring_jumps;
    s_st.burst_max = 0; s_st.wake_gap_max_us = 0; s_st.send_max_us = 0; s_st.isr_gap_max_us = 0; s_st.pass_max_us = 0; s_st.wake_latency_max_us = 0;
}

static uint16_t ip_csum(const uint8_t *p, int n)
{
    uint32_t s = 0;
    for (int i = 0; i < n; i += 2) s += (uint32_t)(p[i] << 8 | p[i + 1]);
    while (s >> 16) s = (s & 0xffff) + (s >> 16);
    return (uint16_t)~s;
}

static void build_header(tx_flow_t *f, const uint8_t dmac[6])
{
    esp_netif_ip_info_t ip;
    esp_netif_get_ip_info(eth_ts_netif(), &ip);
    f->pay_len = (uint16_t)(f->nslots * f->fpp * s_bps);
    uint8_t *h = f->hdr;
    memset(h, 0, HDR_LEN);
    memcpy(h, dmac, 6); memcpy(h + 6, eth_ts_mac(), 6); h[12] = 0x08;
    uint8_t *iph = h + 14;
    uint16_t iplen = (uint16_t)(20 + 8 + AOIP_AUDIO_HDR_LEN + f->pay_len);
    iph[0] = 0x45; iph[1] = 0xB8;                               // DSCP EF
    dw_wr16(iph + 2, iplen);
    iph[6] = 0x40;                                              // DF, id 0: checksum is constant
    iph[8] = 64; iph[9] = 17;
    memcpy(iph + 12, &ip.ip.addr, 4);
    dw_wr32(iph + 16, f->dst_ip);
    dw_wr16(iph + 10, ip_csum(iph, 20));
    uint8_t *udp = iph + 20;
    dw_wr16(udp, AP_TX_SRC_PORT);
    dw_wr16(udp + 2, f->dst_port);
    dw_wr16(udp + 4, (uint16_t)(8 + AOIP_AUDIO_HDR_LEN + f->pay_len));
    udp[8] = AOIP_AUDIO_MAGIC;
}

// ---------------------------------------------------------------------------
// Transmit task: every 250 us, send what the clock has made due.
// ---------------------------------------------------------------------------
static volatile int64_t s_isr_t;

// WAKE SEQUENCE, for the safety net in tx_timer_cb(): the interrupt counts the
// wakes it has given, the task copies the count when it runs.
static volatile uint32_t s_isr_seq, s_task_seq;


static bool IRAM_ATTR tx_timer_cb(gptimer_handle_t tm, const gptimer_alarm_event_data_t *ev, void *arg)
{
    (void)tm; (void)ev; (void)arg;
    static int64_t last;
    const int64_t t = esp_timer_get_time();
    if (last && (uint32_t)(t - last) > s_st.isr_gap_max_us) s_st.isr_gap_max_us = (uint32_t)(t - last);
    last = t;
    s_isr_t = t;
    // SAFETY NET. If the previous wake is still unanswered a whole period
    // later, core 1 is running something else while this task is ready: ask it
    // to reschedule. With the priorities as they are now (see aoip_tx_start)
    // this should never count; it bounds the damage at one period if the
    // kernel's missed reschedule finds another way in.
    BaseType_t hp = pdFALSE;
    if (s_isr_seq != s_task_seq) {
        s_st.wake_rescues++; hp = pdTRUE;       // this ISR runs on core 1 (aoip_tx_start): yield on return
        TaskHandle_t h = xTaskGetCurrentTaskHandleForCore(1);
        int i = 0;
        while (i < RESC_SLOTS && s_resc_task[i] && s_resc_task[i] != h) i++;
        if (i < RESC_SLOTS) { s_resc_task[i] = h; s_resc_n[i]++; } else s_resc_other++;
        if (++s_resc_run > s_resc_run_max) s_resc_run_max = s_resc_run;
        if (!s_resc_first_t) s_resc_first_t = t;
        s_resc_last_t = t;
    } else s_resc_run = 0;
    s_isr_seq++;
    vTaskNotifyGiveFromISR(s_tx_task, &hp);
    return hp == pdTRUE;
}

static int64_t s_pass_end;

static void tick_setup(esp_err_t *out);
static volatile esp_err_t s_tick_err;

static void tx_task(void *arg)
{
    (void)arg;
    {   // the 250 us tick, with its interrupt on THIS core (see aoip_tx_start)
        esp_err_t e = ESP_FAIL;
        tick_setup(&e);
        s_tick_err = e;
    }
    static uint8_t pkt[HDR_LEN + AP_MAX_CH_PER_FLOW * 64 * 4] __attribute__((aligned(4)));
    const uint32_t rate = rate_hz();
    const int64_t  delay = tx_delay_frames();
    // SEND LEAD. A packet is nominally due when the clock reaches its
    // timestamp + fpp. This task wakes every 250 us and was measured waking up
    // to 0.65 ms late, with single sends blocked up to 0.3 ms: sent "on time"
    // the worst packets reached a Prodigy too late (zeros in runs of 16..192
    // samples, the last flow in send order worst). The data is there 2 ms
    // before its timestamp (TX_DELAY), so packets leave one wake period early
    // instead: 0..250 us ahead of nominal when all is well.
    s_lead_frames = (int32_t)(rate / 4000);
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        s_task_seq = s_isr_seq;
        {   // how late did this wake come, and where did the last pass spend its time?
            static int64_t last;
            const int64_t t = esp_timer_get_time();
            if (last && (uint32_t)(t - last) > s_st.wake_gap_max_us) s_st.wake_gap_max_us = (uint32_t)(t - last);
            if (last && t - last > 1000) {
                const uint32_t k = s_gap_n % GAP_LOG;
                s_gap_log[k].t_ms = (uint32_t)(t / 1000); s_gap_log[k].gap_us = (uint32_t)(t - last);
                s_gap_n++;
            }
            if (s_pass_end && (uint32_t)(s_pass_end - last) > s_st.pass_max_us) s_st.pass_max_us = (uint32_t)(s_pass_end - last);
            const uint32_t lat = (uint32_t)(t - s_isr_t);       // timer interrupt -> this task running
            if (lat > s_st.wake_latency_max_us && lat < 100000) s_st.wake_latency_max_us = lat;
            last = t;
        }
        audio_out_pump();                       // USB <-> rings, one block; then send what is due
        uint64_t now_u;
        if (!s_have_w || !mclk_now_samples(&now_u)) continue;
        const int64_t now = (int64_t)now_u;

        // (Re)place each flow on the timeline.
        uint32_t burst[AP_TX_MAX_FLOWS] = {0};
        for (int i = 0; i < AP_TX_MAX_FLOWS; i++) {
            tx_flow_t *f = &s_flow[i];
            if (!f->in_use || !f->live) { f->started = false; continue; }
            const int64_t fpp = f->fpp;
            int64_t lag = now - f->next_ts;
            if (!f->started || lag > (int64_t)rate / 50 || lag < -(int64_t)rate / 50) {
                if (f->started) s_st.resyncs++;
                f->next_ts = now - now % fpp;               // packets start on multiples of fpp
                f->sec = (uint32_t)(f->next_ts / rate);
                f->sub = (uint32_t)(f->next_ts % rate);
                f->started = true;
            }
        }

        // SEND IN ROUNDS, one packet per flow per round, and only a little
        // more than one wake's worth per flow. After a late wake the first
        // version emptied each flow's whole backlog back to back (flow 0's six
        // packets, then flow 1's...): 16-24 frames at line rate where the
        // receiver normally sees one per flow every 167 us. A Prodigy dropped
        // part of such a burst -- zeros in runs of 2-6 packets, later flows
        // worse, and no amount of send lead helped. A backlog now drains over
        // the next few wakes instead.
        bool more = true, batch = false;
        for (int round = 0; more && round < 6; round++) {
            more = false;
            for (int i = 0; i < AP_TX_MAX_FLOWS; i++) {
                tx_flow_t *f = &s_flow[i];
                if (!f->in_use || !f->live || !f->started) continue;
                const int64_t fpp = f->fpp;
                const uint32_t cap = (uint32_t)((rate / 4000 + fpp - 1) / fpp) + 1;   // one wake's worth + 1
                if (burst[i] >= cap || now + s_lead_frames - (f->next_ts + fpp) < 0) continue;

                memcpy(pkt, f->hdr, HDR_LEN);
                dw_wr32(pkt + 14 + 20 + 8 + 1, f->sec);
                dw_wr32(pkt + 14 + 20 + 8 + 5, f->sub);

                uint8_t *d = pkt + HDR_LEN;
                const int64_t src = f->next_ts - delay;
                int64_t w; do { w = s_w; } while (w != s_w);
                if (src + fpp > w || w - src > TXR_FRAMES) {
                    memset(d, 0, f->pay_len);               // not written yet, or overwritten
                    s_st.underruns++;
                } else {
                    const uint32_t nr = f->nruns, step = (uint32_t)f->nslots * s_bps;
                    for (int64_t fr = 0; fr < fpp; fr++, d += step) {
                        const uint8_t *row = s_ring[(uint64_t)(src + fr) & TXR_MASK];
                        for (uint32_t k = 0; k < nr; k++) {
                            const uint32_t r = f->run[k], n = r & 0xff, at = (r >> 8) & 0xff;
                            if (at + n > step) continue;                    // a table from another layout: skip
                            if (r & TXRUN_ZERO) memset(d + at, 0, n);
                            else                memcpy(d + at, row + ((r >> 16) & 0xff), n);
                        }
                    }
                }

                // One take of the transmit mutex for the whole pass (about six
                // packets), and the send timed one packet in sixteen.
                if (!batch) {
                    if (eth_ts_raw_tx_begin() != ESP_OK) { s_st.send_errors++; f->errors++; goto pass_done; }
                    batch = true;
                }
                const bool timed = (s_st.packets & 15) == 0;
                const int64_t t0 = timed ? esp_timer_get_time() : 0;
                if (eth_ts_raw_tx_locked(pkt, HDR_LEN + f->pay_len) == ESP_OK) { s_st.packets++; f->packets++; }
                else { s_st.send_errors++; f->errors++; }
                if (timed) {
                    const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
                    s_st.send_us_sum += dt; s_st.send_us_n++;
                    if (dt > s_st.send_max_us) s_st.send_max_us = dt;
                }

                f->next_ts += fpp;
                f->sub += (uint32_t)fpp;
                if (f->sub >= rate) { f->sub -= rate; f->sec++; }
                if (++burst[i] > s_st.burst_max) s_st.burst_max = burst[i];
                more = true;
            }
        }
    pass_done:
        if (batch) eth_ts_raw_tx_end();
        s_pass_end = esp_timer_get_time();
    }
}

// ---------------------------------------------------------------------------
// Flow server (port 4455) and the keepalive sink
// ---------------------------------------------------------------------------
#define FLOW_TIMEOUT_US   (30 * 1000000LL)

typedef struct { uint32_t ip; uint8_t mac[6]; bool found; } arp_q_t;

static esp_err_t arp_cb(void *ctx)
{
    arp_q_t *q = ctx;
    struct netif *n = netif_default;
    if (!n) return ESP_OK;
    ip4_addr_t a = { .addr = htonl(q->ip) };
    struct eth_addr *eth; const ip4_addr_t *ipr;
    if (etharp_find_addr(n, &a, &eth, &ipr) >= 0) { memcpy(q->mac, eth->addr, 6); q->found = true; }
    else etharp_query(n, &a, NULL);
    return ESP_OK;
}

static void resolve_pending(void)
{
    for (int i = 0; i < AP_TX_MAX_FLOWS; i++) {
        tx_flow_t *f = &s_flow[i];
        if (!f->in_use || f->live || f->mcast) continue;
        arp_q_t q = { .ip = f->dst_ip };
        esp_netif_tcpip_exec(arp_cb, &q);
        if (!q.found) continue;
        build_header(f, q.mac);
        f->started = false;
        f->live = true;
        ESP_LOGI(TAG, "flow %d live: %u slots, fpp %u -> %u.%u.%u.%u:%u (%u pps)", i, f->nslots, f->fpp,
                 (unsigned)(f->dst_ip >> 24), (unsigned)((f->dst_ip >> 16) & 255),
                 (unsigned)((f->dst_ip >> 8) & 255), (unsigned)(f->dst_ip & 255), f->dst_port,
                 (unsigned)(rate_hz() / f->fpp));
    }
}

static void set_slots(tx_flow_t *f, const uint8_t *ids, uint32_t n, uint32_t avail)
{
    for (uint32_t k = 0; k < AP_MAX_CH_PER_FLOW; k++) {
        uint16_t c = (k < n && 2 * k + 2 <= avail) ? dw_rd16(ids + 2 * k) : 0;
        f->ch[k] = (uint8_t)(c <= AP_NTX ? c : 0);
    }
    // runs of consecutive channels (the ring row holds the channels in wire order)
    uint32_t run[AP_MAX_CH_PER_FLOW]; uint8_t nr = 0;
    for (uint32_t k = 0; k < f->nslots; ) {
        uint32_t e = k + 1;
        if (f->ch[k]) while (e < f->nslots && f->ch[e] == f->ch[e - 1] + 1) e++;
        else          while (e < f->nslots && !f->ch[e]) e++;
        run[nr++] = ((e - k) * s_bps) | (k * s_bps) << 8 | (f->ch[k] ? (uint32_t)(f->ch[k] - 1) * s_bps << 16 : TXRUN_ZERO);
        k = e;
    }
    for (uint8_t k = 0; k < nr; k++) f->run[k] = run[k];
    f->nruns = nr;
}

static tx_flow_t *by_handle(const uint8_t *h, uint32_t len)
{
    if (len < 6) return NULL;
    uint32_t idx = dw_rd32(h);
    if (idx >= AP_TX_MAX_FLOWS || !s_flow[idx].in_use || s_flow[idx].mcast || s_flow[idx].cookie != dw_rd16(h + 4)) return NULL;
    return &s_flow[idx];
}

static uint32_t handle_request(const uint8_t *req, uint32_t len, uint32_t peer_ip, uint8_t *out)
{
    const uint16_t op = dw_rd16(req + 6);
    const uint8_t *c = req + DRR_HDR_LEN;
    const uint32_t clen = len - DRR_HDR_LEN;
    uint16_t code = DRR_CODE_OK;
    uint32_t n = DRR_HDR_LEN;

    if (op == DFC_OP_REQUEST && clen > 16) {
        s_st.requests++;
        const uint32_t rate = dw_rd32(c + 2), bits = dw_rd32(c + 6);
        const uint16_t nch = dw_rd16(c + 12), rdo = dw_rd16(c + 14);
        const uint32_t fo = 16u + (uint32_t)nch * 2u + 6u;
        const uint16_t fpp = fo + 2 <= clen ? dw_rd16(c + fo) : 0;
        uint32_t dst = 0; uint16_t dport = 0;
        if (rdo >= DRR_HDR_LEN && (uint32_t)rdo + 8 <= len) { dport = dw_rd16(req + rdo + 2); dst = dw_rd32(req + rdo + 4); }

        if (rate != rate_hz() || bits != rate_enc_bits()) code = DRR_ERR_RATE_MISMATCH;
        else if (!fpp || fpp > 64 || !nch || nch > AP_MAX_CH_PER_FLOW || !dst || !dport ||
                 (uint32_t)nch * fpp * rate_enc_bytes() > TX_PAYLOAD_MAX) code = DRR_ERR_RATE_MISMATCH;
        else {
            // The same destination socket again is the SAME flow being
            // refreshed, not a new one (FPGA project dante_tx.c).
            tx_flow_t *f = NULL;
            for (int i = 0; i < AP_TX_MAX_FLOWS && !f; i++)
                if (s_flow[i].in_use && !s_flow[i].mcast && s_flow[i].peer_ip == peer_ip &&
                    s_flow[i].dst_ip == dst && s_flow[i].dst_port == dport) f = &s_flow[i];
            const bool fresh = !f;
            // A new flow needs a free slot, room under the flow limit of the
            // current mode, and room in the packet-rate budget.
            uint32_t nuni = 0, pps = 0;
            for (int i = 0; i < AP_TX_MAX_FLOWS; i++) {
                if (!s_flow[i].in_use) continue;
                pps += rate_hz() / s_flow[i].fpp;
                if (!s_flow[i].mcast) nuni++;
            }
            const bool room = nuni < aoip_tx_max_unicast() && pps + rate_hz() / fpp <= AP_TX_PPS_BUDGET;
            for (int i = 0; i < AP_TX_MAX_FLOWS && !f && room; i++) if (!s_flow[i].in_use) f = &s_flow[i];
            if (!f) code = DRR_ERR_TOO_MANY_FLOWS;
            else {
                if (fresh || f->fpp != fpp || f->nslots != nch) {
                    f->live = false;                    // header is rebuilt by resolve_pending()
                    f->in_use = false;
                    f->mcast = false; f->bundle = 0;
                    f->peer_ip = peer_ip; f->dst_ip = dst; f->dst_port = dport;
                    f->fpp = fpp; f->nslots = (uint8_t)nch;
                    f->cookie = ++s_cookie; f->packets = 0;
                }
                set_slots(f, c + 16, nch, clen - 16);
                f->last_seen_us = esp_timer_get_time();
                f->in_use = true;
                dw_wr32(out + n, (uint32_t)(f - s_flow)); n += 4;
                dw_wr16(out + n, f->cookie);             n += 2;
                if (fresh)
                    ESP_LOGI(TAG, "flow %d requested by %u.%u.%u.%u: %u slots [%u %u %u %u %u %u %u %u] fpp %u",
                             (int)(f - s_flow), (unsigned)(peer_ip >> 24), (unsigned)((peer_ip >> 16) & 255),
                             (unsigned)((peer_ip >> 8) & 255), (unsigned)(peer_ip & 255), nch,
                             f->ch[0], f->ch[1], f->ch[2], f->ch[3], f->ch[4], f->ch[5], f->ch[6], f->ch[7], fpp);
            }
        }
        if (code != DRR_CODE_OK) {
            s_st.refused++;
            ESP_LOGW(TAG, "flow request refused 0x%04x: %u Hz %u bit, %u slots, fpp %u", code,
                     (unsigned)rate, (unsigned)bits, nch, fpp);
        }
    } else if (op == DFC_OP_UPDATE) {
        tx_flow_t *f = by_handle(c, clen);
        if (!f) code = DRR_ERR_FLOW_EXPIRED;
        else {
            s_st.updates++;
            f->last_seen_us = esp_timer_get_time();
            // With a channel list of the SAME length this is a remap; a bare
            // handle is the keepalive.
            if (clen >= 8 && dw_rd16(c + 6) == f->nslots) set_slots(f, c + 8, f->nslots, clen - 8);
        }
    } else if (op == DFC_OP_STOP) {
        tx_flow_t *f = by_handle(c, clen);
        if (f) {
            ESP_LOGI(TAG, "flow %d stopped by the receiver after %u packets", (int)(f - s_flow), (unsigned)f->packets);
            f->live = false; f->in_use = false;
            s_st.stops++;
        }
    } else {
        code = DRR_ERR_FLOW_EXPIRED;                    // unknown, but ANSWERED
    }

    drr_put_header(out, dw_rd16(req), dw_rd16(req + 4), op, code, (uint16_t)n);
    return n;
}

// ---------------------------------------------------------------------------
// Multicast flows (see aoip_tx.h). Protocol as in inferno (tx_multicasts.rs):
// group 239.255.x.y port 4321, advertised by aoip_mdns.c.
// ---------------------------------------------------------------------------
#include "nvs.h"
#include "aoip_mdns.h"
#define MC_PORT     4321
#define MC_NVS_NS   "txmc"
#define MC_NVS_KEY  "b"
typedef struct { uint16_t id; uint8_t nch, ch[AP_MAX_CH_PER_FLOW]; } mc_saved_t;

static void mc_save(void)
{
    mc_saved_t sv[AP_TX_MAX_MCAST]; memset(sv, 0, sizeof sv);
    int n = 0;
    for (int i = 0; i < AP_TX_MAX_FLOWS && n < AP_TX_MAX_MCAST; i++) {
        const tx_flow_t *f = &s_flow[i];
        if (!f->in_use || !f->mcast) continue;
        sv[n].id = f->bundle; sv[n].nch = f->nslots; memcpy(sv[n].ch, f->ch, sizeof sv[n].ch); n++;
    }
    nvs_handle_t h;
    if (nvs_open(MC_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, MC_NVS_KEY, sv, sizeof sv);
    nvs_commit(h);
    nvs_close(h);
}

// The group address: 239.255.x.y from our MAC and the flow id. Other devices
// pick theirs at random and check mDNS for a clash first; we do not check
// (a clash needs the same two bytes out of 65536).
static uint32_t mc_group(uint16_t id)
{
    const uint8_t *m = eth_ts_mac();
    return 0xEFFF0000u | (uint32_t)(uint8_t)(m[4] ^ m[3]) << 8 | (uint8_t)(m[5] + id * 37u);
}

static esp_err_t mc_add(uint16_t id, const uint8_t *ch, uint32_t nch)
{
    if (id == 0 || nch == 0 || nch > AP_MAX_CH_PER_FLOW) return ESP_ERR_INVALID_ARG;
    tx_flow_t *f = NULL; uint32_t nmc = 0, pps = 0;
    for (int i = 0; i < AP_TX_MAX_FLOWS; i++) {
        if (!s_flow[i].in_use) continue;
        pps += rate_hz() / s_flow[i].fpp;
        if (s_flow[i].mcast) { nmc++; if (s_flow[i].bundle == id) return ESP_ERR_INVALID_STATE; }
    }
    if (nmc >= AP_TX_MAX_MCAST || pps + rate_hz() / mcast_fpp() > AP_TX_PPS_BUDGET) return ESP_ERR_NO_MEM;
    for (int i = AP_TX_MAX_FLOWS - 1; i >= 0 && !f; i--) if (!s_flow[i].in_use) f = &s_flow[i];
    if (!f) return ESP_ERR_NO_MEM;

    f->live = false;
    f->mcast = true; f->bundle = id;
    f->peer_ip = 0; f->dst_ip = mc_group(id); f->dst_port = MC_PORT;
    f->fpp = mcast_fpp(); f->nslots = (uint8_t)nch;
    f->cookie = ++s_cookie; f->packets = 0; f->errors = 0;
    uint8_t ids[2 * AP_MAX_CH_PER_FLOW];
    for (uint32_t k = 0; k < nch; k++) { ids[2 * k] = 0; ids[2 * k + 1] = ch[k]; }
    set_slots(f, ids, nch, 2 * nch);
    const uint8_t mac[6] = { 0x01, 0x00, 0x5e, (uint8_t)((f->dst_ip >> 16) & 0x7f), (uint8_t)(f->dst_ip >> 8), (uint8_t)f->dst_ip };
    build_header(f, mac);
    f->started = false;
    f->in_use = true;
    f->live = true;
    ESP_LOGI(TAG, "multicast flow %u: %u channels [%u %u %u %u %u %u %u %u] fpp %u -> %u.%u.%u.%u:%u", id, (unsigned)nch,
             f->ch[0], f->ch[1], f->ch[2], f->ch[3], f->ch[4], f->ch[5], f->ch[6], f->ch[7], f->fpp,
             (unsigned)(f->dst_ip >> 24), (unsigned)((f->dst_ip >> 16) & 255), (unsigned)((f->dst_ip >> 8) & 255), (unsigned)(f->dst_ip & 255), MC_PORT);
    return ESP_OK;
}

esp_err_t aoip_tx_mcast_create(uint16_t id, const uint8_t *ch, uint32_t nch)
{
    const esp_err_t e = mc_add(id, ch, nch);
    if (e == ESP_OK) { mc_save(); aoip_mdns_republish(); }
    return e;
}

esp_err_t aoip_tx_mcast_delete(uint16_t id)
{
    for (int i = 0; i < AP_TX_MAX_FLOWS; i++) {
        tx_flow_t *f = &s_flow[i];
        if (!f->in_use || !f->mcast || f->bundle != id) continue;
        f->live = false; f->in_use = false; f->mcast = false;
        ESP_LOGI(TAG, "multicast flow %u deleted after %u packets", id, (unsigned)f->packets);
        mc_save();
        aoip_mdns_republish();
        return ESP_OK;
    }
    return ESP_ERR_NOT_FOUND;
}

int aoip_tx_mcast_list(aoip_tx_mcast_t *out, int cap)
{
    int n = 0;
    for (int i = 0; i < AP_TX_MAX_FLOWS && n < cap; i++) {
        const tx_flow_t *f = &s_flow[i];
        if (!f->in_use || !f->mcast) continue;
        out[n].id = f->bundle; out[n].nch = f->nslots; memcpy(out[n].ch, f->ch, sizeof out[n].ch);
        out[n].ip = f->dst_ip; out[n].port = f->dst_port; out[n].fpp = f->fpp;
        n++;
    }
    return n;
}

uint16_t aoip_tx_mcast_of_channel(uint16_t ch1, uint16_t *slot1)
{
    for (int i = 0; i < AP_TX_MAX_FLOWS; i++) {
        const tx_flow_t *f = &s_flow[i];
        if (!f->in_use || !f->mcast) continue;
        for (int k = 0; k < f->nslots; k++)
            if (f->ch[k] == ch1) { if (slot1) *slot1 = (uint16_t)(k + 1); return f->bundle; }
    }
    return 0;
}

static void mc_load(void)
{
    mc_saved_t sv[AP_TX_MAX_MCAST]; size_t sz = sizeof sv;
    nvs_handle_t h;
    if (nvs_open(MC_NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    const esp_err_t e = nvs_get_blob(h, MC_NVS_KEY, sv, &sz);
    nvs_close(h);
    if (e != ESP_OK || sz != sizeof sv) return;
    for (int i = 0; i < AP_TX_MAX_MCAST; i++)       // mDNS starts after this and advertises them
        if (sv[i].id) mc_add(sv[i].id, sv[i].ch, sv[i].nch);
}

static int udp_bind(uint16_t port)
{
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (s < 0 || bind(s, (struct sockaddr *)&a, sizeof(a)) != 0) { ESP_LOGE(TAG, "bind %u failed", port); return -1; }
    return s;
}

static void server_task(void *arg)
{
    (void)arg;
    const int fs = udp_bind(AOIP_PORT_FLOWS), ks = udp_bind(AP_TX_SRC_PORT);
    static uint8_t in[600], out[64];
    ESP_LOGI(TAG, "flow server on %u, %d channels, flows leave from port %u", AOIP_PORT_FLOWS, AP_NTX, AP_TX_SRC_PORT);
    for (;;) {
        fd_set r; FD_ZERO(&r);
        if (fs >= 0) FD_SET(fs, &r);
        if (ks >= 0) FD_SET(ks, &r);
        struct timeval tv = { .tv_sec = 0, .tv_usec = 20000 };
        int rc = select((fs > ks ? fs : ks) + 1, &r, NULL, NULL, &tv);
        if (rc > 0 && fs >= 0 && FD_ISSET(fs, &r)) {
            struct sockaddr_in from; socklen_t fl = sizeof(from);
            int n = recvfrom(fs, in, sizeof(in), 0, (struct sockaddr *)&from, &fl);
            if (n >= DRR_HDR_LEN && dw_rd16(in + 8) == 0) {
                uint32_t m = handle_request(in, (uint32_t)n, ntohl(from.sin_addr.s_addr), out);
                sendto(fs, out, m, 0, (struct sockaddr *)&from, fl);
            }
        }
        if (rc > 0 && ks >= 0 && FD_ISSET(ks, &r)) {
            // Receivers keep a flow alive with small packets from their audio
            // port to ours. Reading them here also keeps lwIP from answering
            // each one with an ICMP port-unreachable.
            struct sockaddr_in from; socklen_t fl = sizeof(from);
            while (recvfrom(ks, in, sizeof(in), MSG_DONTWAIT, (struct sockaddr *)&from, &fl) > 0) {
                const uint32_t ip = ntohl(from.sin_addr.s_addr); const uint16_t port = ntohs(from.sin_port);
                for (int i = 0; i < AP_TX_MAX_FLOWS; i++)
                    if (s_flow[i].in_use && s_flow[i].dst_ip == ip && s_flow[i].dst_port == port)
                        s_flow[i].last_seen_us = esp_timer_get_time();
                s_st.keepalives_rx++;
            }
        }
        resolve_pending();
        const int64_t t = esp_timer_get_time();
        for (int i = 0; i < AP_TX_MAX_FLOWS; i++) {
            tx_flow_t *f = &s_flow[i];
            // The latency mode went down (1 ms -> 0.5 ms): a flow with the big
            // packets of the 1 ms mode would now arrive too late at its
            // receiver. End it; the receiver's next refresh gets "expired" and
            // it asks again with a packet size that fits.
            if (f->in_use && !f->mcast && f->fpp > aoip_tx_fpp_max()) {
                ESP_LOGW(TAG, "flow %d ended: fpp %u is above the %u this latency mode offers", i, f->fpp, aoip_tx_fpp_max());
                f->live = false; f->in_use = false;
                s_st.expired++;
                continue;
            }
            if (f->in_use && !f->mcast && t - f->last_seen_us > FLOW_TIMEOUT_US) {
                ESP_LOGW(TAG, "flow %d expired: nothing from the receiver for %d s (%u packets sent)",
                         i, (int)(FLOW_TIMEOUT_US / 1000000), (unsigned)f->packets);
                f->live = false; f->in_use = false;
                s_st.expired++;
            }
        }
    }
}

// The audio task and its 250 us timer: pump + sender. Needs no address.
static volatile esp_err_t s_tick_err = ESP_ERR_NOT_FINISHED;

static void tick_setup(esp_err_t *out)
{
    const gptimer_config_t tc = { .clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP,
                                  .resolution_hz = 1000000, .intr_priority = 3 };
    gptimer_handle_t tm;
    *out = gptimer_new_timer(&tc, &tm);
    if (*out != ESP_OK) return;
    const gptimer_event_callbacks_t cb = { .on_alarm = tx_timer_cb };
    *out = gptimer_register_event_callbacks(tm, &cb, NULL);     // allocates the interrupt on THIS core
    if (*out != ESP_OK) return;
    const gptimer_alarm_config_t ac = { .alarm_count = 250, .reload_count = 0, .flags.auto_reload_on_alarm = true };
    *out = gptimer_set_alarm_action(tm, &ac);
    if (*out == ESP_OK) *out = gptimer_enable(tm);
    if (*out == ESP_OK) *out = gptimer_start(tm);
}

esp_err_t aoip_tx_start(void)
{
    s_bps = rate_enc_bytes();
    s_ring = heap_caps_calloc(TXR_FRAMES, FRAME_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_ring) return ESP_ERR_NO_MEM;

    // Core 1: core 0 belongs to emac_rx (16 receive channels at 96 kHz are
    // 24 000 packets/s there).
    // PRIORITY: ABOVE EVERY TASK ON EITHER CORE (AP_PRIO_TX = 24).
    //
    // Being the highest task on its own core was not enough. lwIP guards its
    // pools with one mutex (SYS_ARCH_PROTECT -> g_lwip_protect_mutex), taken by
    // the socket users down here on core 1 AND by the Ethernet receive task on
    // core 0. When emac_rx (then priority 24) blocked on it, the holder -- most
    // often tx_flows in select(), priority 5 -- inherited 24. Giving the mutex
    // back drops it to 5 again, and there IDF's SMP kernel misses a reschedule:
    // xQueueGenericSend() only yields if the task it woke should run on THIS
    // core (it is pinned to the other one), and never looks at the "yield
    // required" that the disinheritance returned. So a priority-5 task went on
    // running on core 1 with this task ready, until something else forced a
    // switch: 0.5-0.8 ms late, about once in 5-25 minutes, and the reason the
    // 0.5 ms latency settings would not hold (2026-12-02; caught with a probe
    // of core 1 through esp_ipc_isr: task ready, priority-5 task running, no
    // yield pending). The timer interrupt's own yield request had been skipped
    // too, because at that instant core 1's task had priority 24 > 23.
    // With this task above anything that can lend its priority, a boosted
    // task is still below it and the wake always preempts.
    if (xTaskCreatePinnedToCore(tx_task, "aoip_tx", 4096, NULL, AP_PRIO_TX, &s_tx_task, AP_CORE_CONTROL) != pdPASS)
        return ESP_ERR_NO_MEM;
    // THE 250 us TICK IS A HARDWARE TIMER OF ITS OWN, not an esp_timer.
    // As an ISR-dispatch esp_timer it was seen to miss an alarm outright,
    // twice in seven boots and both within two minutes of start-up: core 0
    // idle, no interrupt for 100 ms (until mDNS's 100 ms esp_timer came due
    // and the list was looked at again), then ~400 callbacks replayed at
    // once. Audio gone for 100 ms each way. A general-purpose timer with
    // auto-reload has no list to lose an entry from.
    //
    // ITS INTERRUPT RUNS ON CORE 1, the sender's own core (allocated there by
    // tick_setup(), called from the sender task). On core 0 it lost the sender for up to
    // 11.6 s (2026-12-09, patching in the controller while streaming): a flash
    // write started on core 1 suspends core 1's scheduler; core 0 resumes
    // first, and a tick in that window finds the sender's core suspended, so
    // FreeRTOS parks the task on xPendingReadyList[CURRENT core] = core 0's
    // (vTaskGenericNotifyGiveFromISR). Only core 0's next xTaskResumeAll()
    // drains that list -- the next flash operation, seconds or minutes later --
    // and until then every tick only bumps the count of a task that is neither
    // blocked nor in a ready list. From core 1 the task lands on core 1's own
    // pending list, which core 1 drains when it resumes. The sender task sets
    // the timer up itself, first thing (tx_task); we wait for its answer.
    for (int i = 0; i < 100 && s_tick_err == ESP_ERR_NOT_FINISHED; i++) vTaskDelay(pdMS_TO_TICKS(10));
    return s_tick_err;
}

// The flow server: once there is an address.
esp_err_t aoip_tx_start_server(void)
{
    mc_load();                                  // saved multicast flows: needs our address, which we now have
    return xTaskCreatePinnedToCore(server_task, "tx_flows", 6144, NULL, AP_PRIO_CONTROL, NULL, AP_CORE_CONTROL) == pdPASS
           ? ESP_OK : ESP_ERR_NO_MEM;
}
