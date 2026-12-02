// The selected sample rate, and what follows from it.
//
// The rate is chosen ONCE at boot (app_config.h: build flag > NVS > default)
// and is then constant for the life of the run, so callers may cache the
// pointer. A runtime value rather than a #define: one binary serves both
// rates and the controller can switch between them.

#ifndef RATE_H
#define RATE_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "app_config.h"

typedef struct {
    uint32_t hz;                // 48000 or 96000
    uint16_t fpp;               // frames per packet we request  (hz / 3000)
    uint32_t latency_min_us;    // lowest receive latency the controller may set
    const char *label;
} rate_profile_t;

// Latch the profile. Call this FIRST in app_main, after nvs_flash_init() (a
// rate set from the controller lives in NVS) and before any audio or network
// hardware is configured.
esp_err_t rate_select(void);

// Rates this build can run: 48 and 96 kHz.
bool rate_supported(uint32_t hz);

// Store `hz` as the rate to boot at; takes effect after a restart.
esp_err_t rate_request(uint32_t hz);

const rate_profile_t *rate_get(void);

static inline uint32_t rate_hz(void) { return rate_get()->hz; }

// True when the rate came from -DSAMPLE_RATE rather than from NVS or the default.
bool rate_is_pinned(void);

#endif // RATE_H
