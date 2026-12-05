// USB NETWORK ADAPTER FOR THE CONTROLLER (2026-12-05, from the AVB16)
//
// A CDC-NCM function next to the audio one: the computer gets a network
// adapter, and the controller on it (Dante Controller) and the web pages
// work through the USB cable alone. It carries only ARP and IPv4 that is
//   unicast      ARC (4440), CMC (8800), the web pages, ...
//   broadcast
//   224.0.0.x    link-local multicast: mDNS (.251), device info (.231),
//                heartbeat (.233), all-hosts, IGMP
// No audio flows (239.x multicast, and unicast flows are addressed to the
// devices, not to the computer), no PTP (224.0.1.129), no IPv6: the audio
// network never sees the computer's chatter, the computer never sees audio.
// This device's own control plane and web page are reached over it too
// (hairpin into lwIP; lwIP's frames for the computer come back from a tap on
// its transmit).
//
//            computer (NCM)
//                 |  ARP + IPv4 (above), 10 Mbit/s at most each way
//        +--------+--------+
//        |      usbnic     |---- this device's lwIP (ARC, CMC, mDNS, web)
//        +--------+--------+
//                 |
//            EMAC (the AoIP network)
//
// The computer's address on the adapter is ours with the locally
// administered bit set; it takes one EMAC address filter. Its frames go out
// on the wire with that source address and the switch learns it on our port.
//
// TinyUSB's NCM state is not thread safe: everything that touches it runs in
// the USB task (usbd_defer_func). Frames wait in two ring buffers, each at
// its own length.
// ---------------------------------------------------------------------------
#include "usbnic.h"
#include "usb_descriptors.h"
#include "eth_ts.h"
#include "app_config.h"
#include <string.h>
#include "tusb.h"
#include "device/usbd_pvt.h"
#include "class/net/net_device.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"

static const char *TAG = "usbnic";

#define NIC_FRAME_MAX     1514
#define NIC_RING_BYTES    6144               // per direction; control frames are mostly < 600 bytes
#define NIC_RATE_BPS      (10000000 / 8)     // 10 Mbit/s, each way
#define NIC_BURST_BYTES   16384

static bool            s_on;
static uint8_t         s_host_mac[6];
static uint8_t         s_our_mac[6];
static RingbufHandle_t s_to_host, s_from_host;   // whole frames, each its own item
static volatile bool   s_backlog;                // a frame for the computer waits for room
static usbnic_stats_t  s_st;

uint8_t tud_network_mac_address[6];          // TinyUSB wants it; the string descriptor carries it

// --------------------------------------------------------------- the setting

bool usbnic_setting(void)
{
    nvs_handle_t h; uint8_t v = 1;
    if (nvs_open("usbnic", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "on", &v); nvs_close(h); }
    return v != 0;
}

esp_err_t usbnic_set_setting(bool on)
{
    nvs_handle_t h;
    esp_err_t e = nvs_open("usbnic", NVS_READWRITE, &h);
    if (e != ESP_OK) return e;
    e = nvs_set_u8(h, "on", on ? 1 : 0);
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e;
}

bool usbnic_is_host(const uint8_t *mac) { return s_on && memcmp(mac, s_host_mac, 6) == 0; }

void usbnic_get_stats(usbnic_stats_t *s) { *s = s_st; s->on = s_on; s->up = s_on && tud_mounted(); }

// ------------------------------------------------------------------ filters

// ARP, and IPv4 that is unicast, broadcast or 224.0.0.x.
static bool is_bcast(const uint8_t *d) { return (d[0] & d[1] & d[2] & d[3] & d[4] & d[5]) == 0xff; }
static bool is_ip(const uint8_t *f, uint32_t len)
{
    if (len < 14 || len > NIC_FRAME_MAX) return false;
    const uint16_t et = (uint16_t)((f[12] << 8) | f[13]);
    if (et == 0x0806) return !(f[0] & 1) || is_bcast(f);
    if (et != 0x0800 || len < 34) return false;
    if (!(f[0] & 1) || is_bcast(f)) return true;
    return f[30] == 224 && f[31] == 0 && f[32] == 0;     // 224.0.0.x
}

// A token bucket per direction.
typedef struct { int64_t t_us; int32_t tokens; } bucket_t;
static bool bucket_take(bucket_t *b, uint32_t bytes)
{
    const int64_t now = esp_timer_get_time();
    int64_t add = (now - b->t_us) * NIC_RATE_BPS / 1000000;
    if (add > 0) { b->tokens = (int32_t)(b->tokens + add > NIC_BURST_BYTES ? NIC_BURST_BYTES : b->tokens + add); b->t_us = now; }
    if (b->tokens < (int32_t)bytes) return false;
    b->tokens -= (int32_t)bytes;
    return true;
}
static bucket_t s_b_to_host = { 0, NIC_BURST_BYTES }, s_b_from_host = { 0, NIC_BURST_BYTES };
static portMUX_TYPE s_b_mux = portMUX_INITIALIZER_UNLOCKED;   // to-host bucket: two producer tasks

// ------------------------------------------------------- towards the computer

static void flush_to_host(void *arg);

static void to_host(const uint8_t *f, uint32_t len)
{
    if (!s_on || !s_to_host || !tud_mounted() || len > NIC_FRAME_MAX) return;
    portENTER_CRITICAL(&s_b_mux);
    const bool ok = bucket_take(&s_b_to_host, len);
    portEXIT_CRITICAL(&s_b_mux);
    if (!ok || xRingbufferSend(s_to_host, f, len, 0) != pdTRUE) { s_st.dropped++; return; }
    usbd_defer_func(flush_to_host, NULL, false);
}

// USB task from here on. TinyUSB copies the frame into its transfer block
// (tud_network_xmit_cb) at once.
typedef struct { const uint8_t *p; size_t n; } frame_ref_t;
static frame_ref_t s_pending;                // taken from the ring, not yet sent

uint16_t tud_network_xmit_cb(uint8_t *dst, void *ref, uint16_t arg)
{
    (void)arg;
    const frame_ref_t *r = (const frame_ref_t *)ref;
    memcpy(dst, r->p, r->n);
    return (uint16_t)r->n;
}

static void flush_to_host(void *arg)
{
    (void)arg;
    for (;;) {
        if (!s_pending.p) {
            s_pending.p = xRingbufferReceive(s_to_host, &s_pending.n, 0);
            if (!s_pending.p) { s_backlog = false; return; }
        }
        if (!tud_network_can_xmit((uint16_t)s_pending.n)) { s_backlog = true; return; }   // the task retries
        tud_network_xmit(&s_pending, 0);
        vRingbufferReturnItem(s_to_host, (void *)s_pending.p);
        s_pending.p = NULL;
        s_st.to_host++;
    }
}

// ------------------------------------------------------- from the computer

static void recv_renew(void *arg) { (void)arg; tud_network_recv_renew(); }

// USB task: keep what may pass; the routing is the usbnic task's.
bool tud_network_recv_cb(const uint8_t *src, uint16_t size)
{
    if (!is_ip(src, size)) {
        s_st.refused++;
        memcpy(s_st.last_refused, src, size < 16 ? size : 16);
        s_st.last_refused_len = size;
    }
    else if (!s_from_host || xRingbufferSend(s_from_host, src, size, 0) != pdTRUE) s_st.dropped++;
    usbd_defer_func(recv_renew, NULL, false);
    return true;
}

void tud_network_init_cb(void)
{
    // Bus reset or (re)configuration: frames for an old session are stale.
    if (!s_to_host) return;
    if (s_pending.p) { vRingbufferReturnItem(s_to_host, (void *)s_pending.p); s_pending.p = NULL; }
    size_t n; void *p;
    while ((p = xRingbufferReceive(s_to_host, &n, 0)) != NULL) vRingbufferReturnItem(s_to_host, p);
}

static void nic_task(void *arg)
{
    (void)arg;
    static uint8_t pad[60];
    for (;;) {
        size_t n;
        uint8_t *f = xRingbufferReceive(s_from_host, &n, pdMS_TO_TICKS(5));
        if (f) {
            if (!bucket_take(&s_b_from_host, n)) {
                s_st.dropped++;
            } else {
                s_st.from_host++;
                const bool to_us = (f[0] & 1) || memcmp(f, s_our_mac, 6) == 0;
                if (memcmp(f, s_our_mac, 6) != 0) {             // not only for us: the network
                    if (n < 60) { memcpy(pad, f, n); memset(pad + n, 0, 60 - n); eth_ts_raw_tx(pad, 60); }
                    else eth_ts_raw_tx(f, n);
                }
                if (to_us) eth_ts_stack_inject(f, n);           // this device's lwIP (hairpin)
            }
            vRingbufferReturnItem(s_from_host, f);
        }
        if (s_backlog) usbd_defer_func(flush_to_host, NULL, false);
    }
}

// ------------------------------------------------- towards the computer

// EMAC receive task, every ARP/IPv4 frame: true = it was the computer's
// alone (lwIP must not see it).
static bool ip_from_wire(const uint8_t *f, uint32_t len)
{
    if (!is_ip(f, len)) return false;
    if (memcmp(f, s_host_mac, 6) == 0) { to_host(f, len); return true; }
    if (f[0] & 1) to_host(f, len);                      // broadcast, mDNS: both
    return false;
}

// What this device's lwIP sends (tcpip task): the computer's share.
static void ip_from_local(const uint8_t *f, size_t len)
{
    if (is_ip(f, len) && ((f[0] & 1) || memcmp(f, s_host_mac, 6) == 0)) to_host(f, len);
}

// ------------------------------------------------------------------- start

void usbnic_init(void)
{
    s_on = usbnic_setting();
    memcpy(s_our_mac, eth_ts_mac(), 6);
    memcpy(s_host_mac, s_our_mac, 6);
    s_host_mac[0] |= 0x02;                        // locally administered: ours, for the computer
    memcpy(tud_network_mac_address, s_host_mac, 6);
    usb_desc_set_nic(s_on, s_host_mac);
    // The rings now, before USB starts: the computer sends (mDNS, IPv6, ...)
    // as soon as it has enumerated, long before usbnic_start() -- on the AoIP
    // USB16 that is after the IP address. A frame into a ring that did not
    // exist yet asserted (1.1.0 first boot, 2026-12-05; the trial rolled
    // back). Until the task runs, frames from the computer just wait here.
    if (s_on) {
        s_to_host   = xRingbufferCreate(NIC_RING_BYTES, RINGBUF_TYPE_NOSPLIT);
        s_from_host = xRingbufferCreate(NIC_RING_BYTES, RINGBUF_TYPE_NOSPLIT);
    }
    ESP_LOGI(TAG, "USB network adapter %s (computer %02x:%02x:%02x:%02x:%02x:%02x)", s_on ? "on" : "off",
             s_host_mac[0], s_host_mac[1], s_host_mac[2], s_host_mac[3], s_host_mac[4], s_host_mac[5]);
}

esp_err_t usbnic_start(void)
{
    if (!s_on) return ESP_OK;
    if (!s_to_host || !s_from_host) return ESP_ERR_NO_MEM;
    eth_ts_mac_filter_add(s_host_mac);           // unicast to the computer
    eth_ts_register_ip_tap(ip_from_wire);
    extern void esp_eth_netif_set_tx_tap(void (*tap)(const uint8_t *frame, size_t len));
    esp_eth_netif_set_tx_tap(ip_from_local);
    BaseType_t ok = xTaskCreatePinnedToCore(nic_task, "usbnic", 3072, NULL, AP_PRIO_USBNIC, NULL, AP_CORE_CONTROL);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
