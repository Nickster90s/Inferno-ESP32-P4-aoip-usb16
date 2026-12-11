#include "aoip_mdns.h"
#include "aoip_tx.h"
#include "rate.h"
#include "aoip_wire.h"
#include "app_config.h"
#include "eth_ts.h"
#include "aoip_info.h"
#include "mdns.h"
#include "nvs.h"
#include "esp_log.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "aoip_mdns";
// THE DEVICE NAME: what Dante Controller shows and what every patch to us
// refers to. Default AP_DEFAULT_NAME-xxxxxx (the MAC's last three bytes, as in
// the mDNS host), so two boards never share it; a name set from the
// controller or the console is kept in NVS ("dev"/"name") -- a rare write.
static char s_name[32] = AP_DEFAULT_NAME;
static char s_factory[32] = AP_DEFAULT_NAME;
#define NAME_NVS_NS  "dev"
#define NAME_NVS_KEY "name"
const char *aoip_mdns_factory_name(void) { return s_factory; }
// The mDNS HOST name is fixed per board and the same in the AoIP and the AVB
// firmware (n-series-usb16-xxxxxx.local, the MAC's last three bytes), so a
// page address survives a rename and a switch between them (2026-12-05).
// The device name is the services' instance name, which is what Dante
// Controller shows -- Dante devices' host names need not match it (a
// Prodigy's is DANTE-IO-xxxxxx.local).
static char s_host[32];
const char *aoip_mdns_host(void) { return s_host; }
static char s_hexid[24];
static bool s_started;

const char *aoip_mdns_hostname(void) { return s_name; }

static void build_hexid(void)
{
    // "id=" is the factory device id: the EUI-64 of the MAC, exactly as the
    // AM2 advertises (id=001dc1fffea1723c). It MUST equal the id in the CMC
    // reply and the info multicast header -- aoip_info.c owns it -- or DC
    // shows the device and then drops it.
    const uint8_t *d = aoip_device_id();
    snprintf(s_hexid, sizeof(s_hexid), "id=%02x%02x%02x%02x%02x%02x%02x%02x",
             d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
}

// TRANSMIT CHANNELS: one _netaudio-chan record each, "<channel>@<device>".
// A receiver resolves the record, reads id/rate/fpp/latency from the TXT
// and asks the SRV target -- our flow server, 4455 -- for a flow. A channel
// that is in a multicast flow also carries "b.<flow id>=<slot>": the
// receiver then joins that bundle's group instead (inferno mdns_server.rs).
// `update`: the record exists, replace its TXT (announced by the library).
static void chan_record(int ch, bool update)
{
    char rate[12], lat[16], fpp[12], nm[8], inst[64], id[8], bkey[12] = "", bval[8] = "", en[12], pcm[16];
    snprintf(rate, sizeof(rate), "%u", (unsigned)rate_hz());
    // Encoding as a Prodigy advertises it (captured 2026-12-09): "en" is the
    // current one, "enc" stays the native 24, "pcm" is "<bytes per sample> e".
    snprintf(en, sizeof(en), "%u", (unsigned)rate_enc_bits());
    snprintf(pcm, sizeof(pcm), "%u e", (unsigned)rate_enc_bytes());
    snprintf(lat, sizeof(lat), "%u", (unsigned)aoip_tx_latency_ns());
    snprintf(fpp, sizeof(fpp), "%u,2", (unsigned)aoip_tx_fpp_max());
    aoip_tx_channel_name((uint16_t)ch, nm, sizeof(nm));
    snprintf(inst, sizeof(inst), "%s@%s", nm, s_name);
    snprintf(id, sizeof(id), "%d", ch);
    uint16_t slot = 0;
    const uint16_t bundle = aoip_tx_mcast_of_channel((uint16_t)ch, &slot);
    if (bundle) { snprintf(bkey, sizeof(bkey), "b.%u", bundle); snprintf(bval, sizeof(bval), "%u", slot); }
    mdns_txt_item_t txt[] = {
        { "txtvers", "2" }, { "dbcp1", "0x1200" }, { "id", id }, { "dbcp", "0x1004" },
        { "rate", rate }, { "en", en }, { "pcm", pcm }, { "enc", "24" },
        { "latency_ns", lat }, { "fpp", fpp }, { "nchan", "8" },
        { bkey, bval },                             // last: left out when the channel is in no bundle
    };
    const size_t n = sizeof(txt) / sizeof(txt[0]) - (bundle ? 0 : 1);
    const esp_err_t e = update ? mdns_service_txt_set_for_host(inst, MDNS_SVC_CHAN, MDNS_PROTO, NULL, txt, (uint8_t)n)
                               : mdns_service_add(inst, MDNS_SVC_CHAN, MDNS_PROTO, AOIP_PORT_FLOWS, txt, n);
    if (e != ESP_OK) ESP_LOGE(TAG, "channel record %s: %s", inst, esp_err_to_name(e));
}

// MULTICAST FLOWS: one _netaudio-bund record each, "<flow id>@<device>", with
// where it goes (a.0 / p.0) and how it is packed. Brings the advertised set in
// line with the transmitter's: withdraws what is gone, adds what is new.
static uint16_t s_bund[AP_TX_MAX_MCAST];            // flow ids advertised now, 0 = free

static void bund_records(void)
{
    aoip_tx_mcast_t mc[AP_TX_MAX_MCAST];
    const int nmc = aoip_tx_mcast_list(mc, AP_TX_MAX_MCAST);
    char inst[64];
    for (int k = 0; k < AP_TX_MAX_MCAST; k++) {
        if (!s_bund[k]) continue;
        bool still = false;
        for (int i = 0; i < nmc; i++) if (mc[i].id == s_bund[k]) still = true;
        if (still) continue;
        snprintf(inst, sizeof(inst), "%u@%s", s_bund[k], s_name);
        mdns_service_remove_for_host(inst, MDNS_SVC_BUND, MDNS_PROTO, NULL);
        s_bund[k] = 0;
    }
    for (int i = 0; i < nmc; i++) {
        bool have = false; int freek = -1;
        for (int k = 0; k < AP_TX_MAX_MCAST; k++) { if (s_bund[k] == mc[i].id) have = true; else if (!s_bund[k] && freek < 0) freek = k; }
        if (have || freek < 0) continue;
        char id[8], nch[8], fpp[8], addr[20], port[8], rate[12], lat[16], en[12];
        snprintf(en, sizeof(en), "%u", (unsigned)rate_enc_bits());
        snprintf(inst, sizeof(inst), "%u@%s", mc[i].id, s_name);
        snprintf(id, sizeof(id), "%u", mc[i].id);
        snprintf(nch, sizeof(nch), "%u", mc[i].nch);
        snprintf(fpp, sizeof(fpp), "%u", mc[i].fpp);
        snprintf(addr, sizeof(addr), "%u.%u.%u.%u", (unsigned)(mc[i].ip >> 24), (unsigned)((mc[i].ip >> 16) & 255),
                 (unsigned)((mc[i].ip >> 8) & 255), (unsigned)(mc[i].ip & 255));
        snprintf(port, sizeof(port), "%u", mc[i].port);
        snprintf(rate, sizeof(rate), "%u", (unsigned)rate_hz());
        snprintf(lat, sizeof(lat), "%u", (unsigned)aoip_tx_latency_ns());
        mdns_txt_item_t txt[] = {
            { "txtvers", "1" }, { "id", id }, { "nchan", nch }, { "latency_ns", lat }, { "fpp", fpp },
            { "rate", rate }, { "enc", en }, { "a.0", addr }, { "p.0", port },
        };
        const esp_err_t e = mdns_service_add(inst, MDNS_SVC_BUND, MDNS_PROTO, AOIP_PORT_FLOWS, txt, sizeof(txt) / sizeof(txt[0]));
        if (e != ESP_OK) ESP_LOGE(TAG, "bundle record %s: %s", inst, esp_err_to_name(e));
        else s_bund[freek] = mc[i].id;
    }
}

static esp_err_t publish(void)
{
    mdns_txt_item_t arc_txt[] = {
        { "arcp_vers",   "2.8.9" },
        { "arcp_min",    "0.2.4" },
        { "router_vers", "4.4.0" },
        { "router_info", "N-Series AoIP" },   // shown as "AoIP Model" in DC
        { "mf",          "N-Series" },
        { "model",       "_00000000000000ff" },
    };

    // channels= : USE THE KNOWN-GOOD CONSTANT. DO NOT INVENT ONE.
    //
    // The FPGA project invented a plausible-looking value and AoIP Controller
    // responded by never sending the device a single packet -- no ARC, no CMC,
    // no subscription command -- across 75 s of capture including a click on
    // the device in Device View. It displayed the device and never spoke to it:
    // blank Subscription Status, 0 bandwidth, grey Latency Status, three
    // symptoms from this one field.
    //
    //     AM2   0x6000004d
    //     A16R  0x6000017f
    //     invented 0x60000130   <- shared NOT ONE bit with either
    //
    // Nobody has decoded the bits. inferno hardcodes the AM2's value with a
    // literal "// ???" rather than compute one. Do the same.
    mdns_txt_item_t cmc_txt[] = {
        { "id",          s_hexid + 3 },
        { "process",     "0" },
        { "cmcp_vers",   "1.2.0" },
        { "cmcp_min",    "1.0.0" },
        { "server_vers", "4.1.0" },
        { "channels",    "0x6000004d" },
        { "mf",          "N-Series" },
        { "model",       "_00000000000000ff" },
    };

    // ARC and CMC LAST. The mDNS component announces services newest first, in
    // ONE packet of at most 32 answers; the rest is never announced, only
    // answered when asked. Added first, arc and cmc fell off the end after a
    // rename (http + 7 channels filled the packet), so Dante Controller never
    // saw the new name until it searched again (2026-12-11).
    for (int ch = 1; ch <= AP_NTX; ch++) chan_record(ch, false);
    memset(s_bund, 0, sizeof(s_bund));
    bund_records();
    mdns_service_add(s_name, "_http", "_tcp", 80, NULL, 0);   // the web page
    ESP_ERROR_CHECK(mdns_service_add(s_name, MDNS_SVC_CMC, MDNS_PROTO,
                                     AOIP_PORT_CMC, cmc_txt,
                                     sizeof(cmc_txt) / sizeof(cmc_txt[0])));
    ESP_ERROR_CHECK(mdns_service_add(s_name, MDNS_SVC_ARC, MDNS_PROTO,
                                     AOIP_PORT_ARC, arc_txt,
                                     sizeof(arc_txt) / sizeof(arc_txt[0])));
    ESP_LOGI(TAG, "advertised %s: arc:%d cmc:%d", s_name,
             AOIP_PORT_ARC, AOIP_PORT_CMC);
    return ESP_OK;
}

esp_err_t aoip_mdns_start(void)
{
    ESP_ERROR_CHECK(mdns_init());
    build_hexid();
    const uint8_t *m = eth_ts_mac();
    snprintf(s_host, sizeof(s_host), "n-series-usb16-%02x%02x%02x", m[3], m[4], m[5]);
    snprintf(s_factory, sizeof(s_factory), "%s-%02x%02x%02x", AP_DEFAULT_NAME, m[3], m[4], m[5]);
    strcpy(s_name, s_factory);
    {
        nvs_handle_t h; size_t n = sizeof(s_name);
        if (nvs_open(NAME_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
            char v[32];
            if (nvs_get_str(h, NAME_NVS_KEY, v, &n) == ESP_OK && v[0]) strcpy(s_name, v);
            nvs_close(h);
        }
        ESP_LOGI(TAG, "device name %s (factory %s)", s_name, s_factory);
    }
    ESP_ERROR_CHECK(mdns_hostname_set(s_host));
    ESP_ERROR_CHECK(mdns_instance_name_set(s_name));
    s_started = true;
    return publish();
}

esp_err_t aoip_mdns_republish(void)
{
    if (!s_started) return ESP_OK;                  // start-up advertises what is there by then
    // NOT remove-all-and-publish: that is ~40 goodbyes and announcements in one
    // burst, and receivers were seen keeping the old TXT of some channels (a
    // Prodigy then held on to a unicast flow for them; avahi showed the same
    // stale records). Bundles first, then each channel's TXT in place.
    bund_records();
    for (int ch = 1; ch <= AP_NTX; ch++) chan_record(ch, true);
    return ESP_OK;
}

esp_err_t aoip_mdns_set_name(const char *name)
{
    if (!name || !*name) return ESP_ERR_INVALID_ARG;
    strncpy(s_name, name, sizeof(s_name) - 1);
    s_name[sizeof(s_name) - 1] = 0;
    nvs_handle_t h;
    if (nvs_open(NAME_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        if (strcmp(s_name, s_factory) == 0) nvs_erase_key(h, NAME_NVS_KEY);   // back to the default
        else nvs_set_str(h, NAME_NVS_KEY, s_name);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGW(TAG, "device name -> %s", s_name);
    mdns_service_remove_all();
    mdns_instance_name_set(s_name);
    return publish();
}
