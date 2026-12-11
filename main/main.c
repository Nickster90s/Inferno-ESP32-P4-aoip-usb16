// 16x16 USB (UAC2) <-> AoIP bridge on a Waveshare ESP32-P4-ETH.
// Derived from the 8-channel DAC receiver (esp32p4-aoip-rx); the DAC, I2S and
// APLL are gone and the USB host takes their place (audio_out.c).
//
// Bring-up order matters and is not arbitrary:
//
//   1. Ethernet, because everything else needs a MAC address and a link.
//   2. I2S, because the APLL must already be running at the media rate before
//      mclk_hw can read back the coefficients it is going to trim, and before
//      the PCM1690 will accept a control write.
//   3. PTP, because the media clock has no timeline without it.
//   4. The jitter buffer and audio task, which idle on silence until anchored.
//   5. The control plane last, because a subscription that arrives before
//      there is a clock has nowhere to put its audio.
//
// See README.md for what is verified, what is unverified, and the bring-up
// order to follow on the bench -- which is NOT the same as this list.

#include <string.h>
#include "app_config.h"
#include "rate.h"
#include "eth_ts.h"
#include "ptpv1.h"
#include "media_clock.h"
#include "audio_out.h"
#include "jitterbuf.h"
#include "aoip_rx.h"
#include "aoip_tx.h"
#include "aoip_arc.h"
#include "aoip_mdns.h"
#include "usbnic.h"
#include "netcfg.h"
#include "aoip_info.h"
#include "subscriber.h"
#include "telem.h"
#include "console.h"
#include "web.h"
#include "sync_led.h"
#include "aoip_wire.h"

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "lwip/igmp.h"
#include "mdns.h"
#include "lwip/netif.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "main";

static void wait_for_ip(void)
{
    for (int i = 0; i < 300; i++) {          // 30 s, then carry on regardless
        esp_netif_ip_info_t ip;
        if (eth_ts_link_up() &&
            esp_netif_get_ip_info(eth_ts_netif(), &ip) == ESP_OK && ip.ip.addr) {
            ESP_LOGI(TAG, "address " IPSTR, IP2STR(&ip.ip));
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    ESP_LOGW(TAG, "no address yet -- continuing; link-local should appear");
}

// IGMP KEEPER. A link loss (a switch reboot, a cable, our own EMAC restart)
// makes esp_netif take the interface down, and lwIP's igmp_stop() then FREES
// every group membership; nothing joins them again when the link returns. The
// sockets still think they are members, so no error shows -- but the switch
// hears no reports, stops forwarding the PTP group, and the media clock runs
// free (bench, 2026-10-10: Luminex firmware update, 0 Syncs afterwards, DAC8
// missing from Araneo's IGMP tab). This puts back any group lwIP lost, and
// restarts mDNS, which the link loss stopped as well.
static const uint32_t s_groups[] = {
    PTP1_GROUP_IP,   // 224.0.1.129 PTP primary
    0xE00000E7,      // 224.0.0.231 AoIP info
    0xE00000E9,      // 224.0.0.233 AoIP heartbeat
    0xEFFFFFFF,      // 239.255.255.255 (what Araneo files "Dante" under)
};

static esp_err_t igmp_rejoin_cb(void *ctx)
{
    int *rejoined = ctx;
    struct netif *n = netif_default;
    if (!n || !netif_is_up(n) || !netif_is_link_up(n) ||
        ip4_addr_isany_val(*netif_ip4_addr(n))) return ESP_OK;
    for (size_t i = 0; i < sizeof(s_groups) / sizeof(s_groups[0]); i++) {
        ip4_addr_t a = { .addr = htonl(s_groups[i]) };
        if (!igmp_lookfor_group(n, &a) && igmp_joingroup_netif(n, &a) == ERR_OK)
            (*rejoined)++;
    }
    return ESP_OK;
}

static void igmp_keeper_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        int rejoined = 0;
        esp_netif_tcpip_exec(igmp_rejoin_cb, &rejoined);
        if (!rejoined) continue;
        ESP_LOGW(TAG, "IGMP: re-joined %d group(s) lost with the link", rejoined);
        // mDNS went down with the link too, and comes back only on a "got
        // IP" event, which a link-local address never posts: the board kept
        // playing but answered no query, and the controller dropped it once
        // its cache ran out (bench, 2026-10-10, after a cable pull).
        mdns_netif_action(eth_ts_netif(), MDNS_EVENT_DISABLE_IP4);
        mdns_netif_action(eth_ts_netif(), MDNS_EVENT_ENABLE_IP4 | MDNS_EVENT_ANNOUNCE_IP4);
        ESP_LOGW(TAG, "mDNS: re-enabled and announced");
    }
}

// Status line every 5 s: USB state, buffer health, and where the CPU goes.
static void status_task(void *arg)
{
    (void)arg;
    audio_usb_stats_t a = {0}, b;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        audio_out_get_usb_stats(&b);
        jb_stats_t jb; jb_get_stats(&jb);
        aoip_rx_stats_t rx; aoip_rx_get_stats(&rx);
        ESP_LOGI(TAG, "usb %s  cap %s %+u fr (pkts %u/%u/%u)  play %s %+u fr (lost %u, placed %u, lvl %d..%d fr, fb %+d ppm)  pump max %u us  steps %u glitch %u | "
                 "ptp %s  rx %u pkt  late %u  underrun %u fr  level %d | heap %u",
                 b.mounted ? (b.high_speed ? "HS" : "FS") : "--",
                 b.cap_on ? "on" : "off", (unsigned)(b.cap_frames - a.cap_frames),
                 (unsigned)b.cap_sizes[0], (unsigned)b.cap_sizes[1], (unsigned)b.cap_sizes[2],
                 b.play_on ? "on" : "off", (unsigned)(b.play_frames - a.play_frames), (unsigned)b.play_underruns,
                 (unsigned)b.play_steps, (int)(b.play_lvl_min == 9999 ? 0 : b.play_lvl_min), (int)(b.play_lvl_max == -9999 ? 0 : b.play_lvl_max),
                 (int)((int64_t)b.fb_adj * 1000000 / (int64_t)((rate_hz() / 8000) << 16)),
                 (unsigned)b.pump_max_us, (unsigned)b.steps, (unsigned)b.glitches,
                 g_ptpv1.locked ? "LOCKED" : "unlocked", (unsigned)rx.packets,
                 (unsigned)jb.pkt_late, (unsigned)jb.frames_underrun, (int)jb.level_frames,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        { extern uint32_t g_mclk_fast_skips, g_mclk_fast_jumps, g_eth_ts_torn_reads;
          ESP_LOGI(TAG, "usb gaps max: play %u us  cap %u us  feedback %u us (%u sent, %u failed) | fast clock: %u bad pairs, %u jumps | ptp reads across a second: %u",
                   (unsigned)b.out_gap_max_us, (unsigned)b.in_gap_max_us, (unsigned)b.fb_gap_max_us, (unsigned)b.fb_sent,
                   (unsigned)b.fb_failed, (unsigned)g_mclk_fast_skips, (unsigned)g_mclk_fast_jumps, (unsigned)g_eth_ts_torn_reads); }
        a = b;
        {
            static aoip_tx_stats_t t0; aoip_tx_stats_t t; aoip_tx_get_stats(&t);
            if (t.flows || t.requests != t0.requests)
                ESP_LOGI(TAG, "tx %u flows  %u pkt/s  send %u.%u us  err %u  silent %u  resync %u  ringjump %u  burst max %u  wake gap max %u (isr gap %u, isr->task %u, pass %u) us  rescued %u  send max %u us | req %u refused %u upd %u stop %u expired %u  ka %u",
                         (unsigned)t.flows, (unsigned)((t.packets - t0.packets) / 5),
                         (unsigned)(t.send_us_n != t0.send_us_n ? (t.send_us_sum - t0.send_us_sum) / (t.send_us_n - t0.send_us_n) : 0),
                         (unsigned)(t.send_us_n != t0.send_us_n ? (t.send_us_sum - t0.send_us_sum) * 10 / (t.send_us_n - t0.send_us_n) % 10 : 0),
                         (unsigned)t.send_errors, (unsigned)t.underruns, (unsigned)t.resyncs, (unsigned)t.ring_jumps, (unsigned)t.burst_max, (unsigned)t.wake_gap_max_us, (unsigned)t.isr_gap_max_us, (unsigned)t.wake_latency_max_us, (unsigned)t.pass_max_us, (unsigned)t.wake_rescues, (unsigned)t.send_max_us,
                         (unsigned)t.requests, (unsigned)t.refused, (unsigned)t.updates, (unsigned)t.stops,
                         (unsigned)t.expired, (unsigned)t.keepalives_rx);
            {   // return path: packets that never arrived or came too late, per receive flow
                uint32_t m[AP_MAX_FLOWS]; char ml[80]; int mo = 0;
                for (int i = 0; i < AP_MAX_FLOWS; i++) { m[i] = aoip_rx_flow_missed((uint8_t)i); mo += snprintf(ml + mo, sizeof(ml) - mo, "%u ", (unsigned)m[i]); }
                jb_stats_t js; jb_get_stats(&js);
                ESP_LOGI(TAG, "rx flows missed (cumulative): %s partial-late frames %u  tightest margin %d fr | to lwIP: longest %u us, dropped %u", ml, (unsigned)js.frames_part_late, (int)g_rx_margin_min, (unsigned)eth_ts_net_in_take_max_us(), (unsigned)eth_ts_net_in_dropped());
                g_rx_margin_min = 100000;
                static uint32_t lf;
                if (lf + AOIP_RX_LATE_LOG < g_rx_late_n) lf = g_rx_late_n - AOIP_RX_LATE_LOG;
                for (; lf < g_rx_late_n; lf++) {
                    const aoip_rx_late_t *e = &g_rx_late[lf % AOIP_RX_LATE_LOG];
                    ESP_LOGW(TAG, "RXLATE #%u t=%u ms flow %u margin %d fr | frame spacing us: %u %u %u %u %u %u %u %u %u %u %u [%u]", (unsigned)lf, (unsigned)e->t_ms, e->port, e->margin,
                             e->gaps[0], e->gaps[1], e->gaps[2], e->gaps[3], e->gaps[4], e->gaps[5], e->gaps[6], e->gaps[7], e->gaps[8], e->gaps[9], e->gaps[10], e->gaps[11]);
                }
            }
            static char fl[420];
            int mb; bool fd; eth_ts_link_info(&mb, &fd);
            extern uint32_t eth_ts_riwt(void);
            if (aoip_tx_describe(fl, sizeof(fl))) ESP_LOGI(TAG, "link %d %s  riwt %u  flows %s", mb, fd ? "FULL" : "HALF", (unsigned)eth_ts_riwt(), fl);
            if (aoip_tx_stall_report(fl, sizeof(fl))) ESP_LOGW(TAG, "STALL %s", fl);
            t0 = t;
        }
        {
            static uint32_t f0;
            const uint32_t f = eth_ts_rx_frames();
            if (f != f0) ESP_LOGI(TAG, "rx %u frames/s", (unsigned)((f - f0) / 5));
            f0 = f;
        }

        // CPU, WITHOUT uxTaskGetSystemState(): that call suspends the scheduler
        // while it walks every task, and on core 1 it held the pump off for
        // ~9 ms every time (the pump stepped, the transmit ring fell behind).
        // Tasks are read one at a time instead; the handles are looked up once.
        static const char *names[] = { "emac_rx", "aoip_tx", "tusb", "tiT", "aoip_rx", "ptpv1", "status" };
        enum { NT = sizeof(names) / sizeof(names[0]) + 2 };
        static TaskHandle_t th[NT]; static configRUN_TIME_COUNTER_TYPE prev[NT]; static int64_t prev_us; static bool looked;
        if (!looked) {
            for (int i = 0; i < NT - 2; i++) th[i] = xTaskGetHandle(names[i]);
            th[NT - 2] = xTaskGetIdleTaskHandleForCore(0);
            th[NT - 1] = xTaskGetIdleTaskHandleForCore(1);
            looked = true;
        }
        const int64_t now_us = esp_timer_get_time();
        char line[256]; int o = 0;
        for (int i = 0; i < NT; i++) {
            if (!th[i]) continue;
            TaskStatus_t ts;
            vTaskGetInfo(th[i], &ts, pdFALSE, eRunning);    // no stack scan, no state lookup
            const configRUN_TIME_COUNTER_TYPE c = ts.ulRunTimeCounter;
            const double pct = prev_us ? 100.0 * (double)(configRUN_TIME_COUNTER_TYPE)(c - prev[i]) / (double)(now_us - prev_us) : 0;
            prev[i] = c;
            o += snprintf(line + o, sizeof(line) - o, "%s %.1f  ",
                          i < NT - 2 ? names[i] : (i == NT - 2 ? "idle0" : "idle1"), pct);
        }
        prev_us = now_us;
        ESP_LOGI(TAG, "cpu %% of one core: %s", line);
    }
}

void app_main(void)
{
    // FIRST, before any clock or peripheral is configured: which rate are
    // we? Everything downstream derives from it. NVS comes first only
    // because a rate chosen in the controller is stored there; the rate pin
    // is still read while it is just a pin.
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(rate_select());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // 1. Ethernet
    ESP_ERROR_CHECK(eth_ts_init());
    netcfg_apply(eth_ts_netif());      // static address from Dante Controller, or DHCP / link-local
    // One GROUP entry of the EMAC's 8 address filters, before anything
    // joins: all link-local IP multicast (224.0.0.x: all-hosts, mDNS, device
    // info .231, heartbeat .233 -- lwIP's joins took an entry each, duplicates
    // included). Frees entries for the USB network adapter's computer
    // (usbnic.c) and for multicast flows.
    static const uint8_t IP_LL_MCAST[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0x00 };
    eth_ts_mac_group_add(IP_LL_MCAST, 0x20);
    ESP_ERROR_CHECK(eth_ts_start());

    // Hardware multicast filter. The FPGA needed a gateware equivalent of this
    // and measured 21% of control-plane round-trips lost without it; the EMAC
    // gives it to us for free. The 224.0.0.0/24 entries are not optional --
    // dropping IGMP queries breaks nothing immediately and then the switch
    // quietly stops forwarding our groups.
    //
    // The EMAC has 8 filter slots. Until 1.0.4 every add took one, duplicate
    // or not, and a 9th failed; since 1.1.0 the 224.0.0.x group entry above
    // covers 224.0.0.1, mDNS, .231 and .233 (and lwIP's duplicate joins), so
    // only PTP (224.0.1.129), 239.255.255.255, the USB adapter's computer and
    // multicast flows take entries. The two calls here are what is needed
    // BEFORE there is an address -- now covered by the group, kept for the
    // record: mDNS must reach us before the PTP join (which needs an address);
    // without it a snooping switch sent nothing and the RX watchdog restarted
    // the EMAC over and over (bench, 2026-10-10).
    eth_ts_mcast_allow(0xE0000001);   // 224.0.0.1   all-hosts / IGMP
    eth_ts_mcast_allow(0xE00000FB);   // 224.0.0.251 mDNS

    // NO IP WAIT HERE. Nothing until the control plane needs an address:
    // PTP Sync reception, stepping and the frequency estimate run on link
    // alone, and link-local addressing takes ~10 s (RFC 3927 probing) that
    // used to sit in front of PTP -- a fifth of the time to Sync green.

    // 2. Audio clock and DAC
    usbnic_init();                    // picks the USB descriptor: with or without the network adapter
    ESP_ERROR_CHECK(audio_out_init());

    // 3. Media clock -- reads back the APLL the I2S driver just programmed
    jb_init();
    ESP_ERROR_CHECK(mclk_init(audio_out_dma_depth_frames()));

    // 4. PTP, then audio out. The audio task emits silence until anchored.
    ESP_ERROR_CHECK(telem_start());
    ESP_ERROR_CHECK(ptpv1_start());
    ESP_ERROR_CHECK(audio_out_start());
    ESP_ERROR_CHECK(aoip_tx_start());          // the audio task: pump + sender
    ESP_ERROR_CHECK(aoip_rx_start());

    // Discipline ARMED. It started disarmed for bring-up (as rx_gate did on
    // the FPGA), but feed-forward alone lets the phase drift: +2 ms in 3.7 h
    // on the bench, so the configured latency was not the real one. It only
    // acts once PTP is locked; console 'a 0' disarms it.
    mclk_arm(true);

    // 5. Control plane -- the only part that needs an address.
    wait_for_ip();

    // IGMP JOIN for the PTP group. The MAC filter above lets Sync in before
    // there is an address, but a switch with IGMP snooping forwards a group
    // only to ports that have JOINED it -- and nothing here ever had. It
    // worked while the clock leader shared an unmanaged switch with us; when a
    // leader elsewhere took over, not one Sync arrived (bench: 0 Syncs, no
    // master, every packet discarded, silence). lwIP keeps the membership and
    // answers the switch's queries for as long as this socket is open.
    {
        int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        struct ip_mreq mr = { .imr_multiaddr.s_addr = htonl(PTP1_GROUP_IP),
                              .imr_interface.s_addr = htonl(INADDR_ANY) };
        if (s < 0 || setsockopt(s, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mr, sizeof(mr)) != 0)
            ESP_LOGW(TAG, "IGMP join of the PTP group failed");
        else
            ESP_LOGI(TAG, "joined PTP group 224.0.1.129 (IGMP)");
    }

    // Identity first: mDNS id= is read from aoip_info.
    ESP_ERROR_CHECK(aoip_tx_start_server());   // before mDNS: the channel records point at it
    ESP_ERROR_CHECK(aoip_info_start());
    ESP_ERROR_CHECK(aoip_mdns_start());
    ESP_ERROR_CHECK(aoip_arc_start());
    ESP_ERROR_CHECK(subscriber_start());
    ESP_ERROR_CHECK(console_start());
    if (usbnic_start() != ESP_OK) ESP_LOGW(TAG, "USB network adapter did not start");
    if (web_start() != ESP_OK) ESP_LOGW(TAG, "web page did not start");
    if (sync_led_start() != ESP_OK) ESP_LOGW(TAG, "sync LED did not start");
    xTaskCreate(igmp_keeper_task, "igmp_keep", 3072, NULL, 2, NULL);
    // Core 1, lowest priority: core 0 is the receive core and has none to spare.
    xTaskCreatePinnedToCore(status_task, "status", 4096, NULL, 1, NULL, AP_CORE_CONTROL);

    ESP_LOGI(TAG, "up: %d channels, %s, PCM %u on the network, USB 32-bit, fpp %u, latency %u us",
             AP_NCH, rate_get()->label, (unsigned)rate_enc_bits(),
             rate_get()->fpp, (unsigned)mclk_get_latency_us());
}
