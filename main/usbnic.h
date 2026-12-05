#pragma once
// USB network adapter for the controller on the computer (Dante Controller)
// and the web pages: a CDC-NCM function next to the audio one, which carries
// ARP and IPv4 (unicast, broadcast, 224.0.0.x) between the computer and the
// network, this device included. See usbnic.c.
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    bool     on;            // the function is in the USB descriptor (setting, takes a reboot)
    bool     up;            // the host has the adapter open
    uint32_t to_host;       // frames handed to the host (network + this device)
    uint32_t from_host;     // frames the host sent that were let through
    uint32_t refused;       // frames from the host that are not ARP / IPv4 as above
    uint32_t dropped;       // queue full or over the rate limit
    uint8_t  last_refused[16];   // first bytes of the last refused frame (diagnostics)
    uint16_t last_refused_len;
} usbnic_stats_t;

bool      usbnic_setting(void);              // stored choice (default on)
esp_err_t usbnic_set_setting(bool on);       // store; takes effect at the next boot
void      usbnic_init(void);                 // before audio_out_init(): picks the USB descriptor
esp_err_t usbnic_start(void);                // once the network is up
void      usbnic_get_stats(usbnic_stats_t *s);
bool      usbnic_is_host(const uint8_t *mac);        // the computer's address on the adapter
