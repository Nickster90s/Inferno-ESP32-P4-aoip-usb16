#include "rate.h"
#include "esp_log.h"

static const char *TAG = "rate";

// Lowest receive latency the controller may set. A packet stamped T is sent
// fpp samples after T and has to cross the network and our receive path
// before the capture side reads slot T + latency.
#define LATENCY_MIN_US   500

static const rate_profile_t s_profiles[] = {
    { .hz = AP_RATE_48K, .fpp = AP_RATE_48K / AP_BLOCKS_PER_S, .label = "48 kHz" },    // 16
    { .hz = AP_RATE_96K, .fpp = AP_RATE_96K / AP_BLOCKS_PER_S, .label = "96 kHz" },    // 32
};

static rate_profile_t s_current;

const rate_profile_t *rate_get(void) { return &s_current; }
bool rate_is_pinned(void) { return AP_RATE_PINNED; }

// ---------------------------------------------------------------------------
// Rate chosen from the controller, kept in NVS. Precedence at boot:
//   -DSAMPLE_RATE (pinned)  >  NVS "rate" (set from the controller)  >  default
// ---------------------------------------------------------------------------
#include "nvs.h"
#define RATE_NVS_NS   "rate"
#define RATE_NVS_KEY  "hz"

static uint32_t nvs_rate(void)
{
    nvs_handle_t h; uint32_t v = 0;
    if (nvs_open(RATE_NVS_NS, NVS_READONLY, &h) != ESP_OK) return 0;
    if (nvs_get_u32(h, RATE_NVS_KEY, &v) != ESP_OK) v = 0;
    nvs_close(h);
    return v;
}

bool rate_supported(uint32_t hz)
{
    for (size_t i = 0; i < sizeof(s_profiles) / sizeof(s_profiles[0]); i++)
        if (s_profiles[i].hz == hz) return true;
    return false;
}

esp_err_t rate_request(uint32_t hz)
{
    if (AP_RATE_PINNED) return ESP_ERR_NOT_SUPPORTED;
    if (!rate_supported(hz)) return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;
    esp_err_t err = nvs_open(RATE_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u32(h, RATE_NVS_KEY, hz);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static uint32_t s_enc = AP_ENC_DEFAULT;
uint32_t rate_enc_bits(void) { return s_enc; }
bool rate_enc_supported(uint32_t bits) { return bits == 24 || bits == 32; }

#define ENC_NVS_KEY  "enc"

esp_err_t rate_enc_request(uint32_t bits)
{
    if (!rate_enc_supported(bits)) return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;
    esp_err_t err = nvs_open(RATE_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u32(h, ENC_NVS_KEY, bits);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static void enc_select(void)
{
    nvs_handle_t h; uint32_t v = 0;
    if (nvs_open(RATE_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u32(h, ENC_NVS_KEY, &v) != ESP_OK) v = 0;
        nvs_close(h);
    }
    s_enc = rate_enc_supported(v) ? v : AP_ENC_DEFAULT;
}

static const char *s_source = "default";

esp_err_t rate_select(void)
{
    uint32_t want = AP_RATE_DEFAULT;
    enc_select();

    if (AP_RATE_PINNED) {
        s_source = "build-time -DSAMPLE_RATE";
    } else {
        uint32_t v = nvs_rate();
        if (v && rate_supported(v)) { want = v; s_source = "controller (NVS)"; }
    }

    for (size_t i = 0; i < sizeof(s_profiles) / sizeof(s_profiles[0]); i++) {
        if (s_profiles[i].hz == want) {
            s_current = s_profiles[i];
            s_current.latency_min_us = LATENCY_MIN_US;

            ESP_LOGW(TAG, "===== %s =====", s_current.label);
            ESP_LOGI(TAG, "  source      %s", s_source);
            ESP_LOGI(TAG, "  fpp %u requested, %u pps per flow", s_current.fpp,
                     (unsigned)(s_current.hz / s_current.fpp));
            ESP_LOGI(TAG, "  latency     %u..%u us",
                     (unsigned)s_current.latency_min_us, AP_LATENCY_US_MAX);
            ESP_LOGW(TAG, "  encoding    PCM %u on the network, USB 32 bit", (unsigned)s_enc);
            return ESP_OK;
        }
    }

    ESP_LOGE(TAG, "no profile for %u Hz", (unsigned)want);
    return ESP_ERR_INVALID_ARG;
}
