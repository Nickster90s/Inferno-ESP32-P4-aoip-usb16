// Transmit: host playback (USB) -> AoIP flows.
//
//   pump (audio_out.c) --aoip_tx_write--> transmit ring --tx task--> EMAC
//
// A receiver that resolves one of our channels asks the flow server (port
// 4455) for a flow: which of our channels in which slots, how many frames per
// packet, and where to send. The transmit task then emits that flow's packets
// on the PTP timeline, straight to the EMAC (no lwIP: at 96 kHz a 4-channel
// flow is 12 000 packets/s).

#ifndef AOIP_TX_H
#define AOIP_TX_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "app_config.h"

#define AP_NTX              AP_NCH      // transmit channels = USB playback channels
#define AP_TX_MAX_FLOWS     8
#define AP_TX_SRC_PORT      14400       // source port of every flow; receivers send their keepalives here

typedef struct {
    uint32_t flows;             // active now
    uint32_t packets;           // sent
    uint32_t send_errors;       // esp_eth_transmit refused
    uint32_t underruns;         // packets sent as silence: ring had no data yet
    uint32_t resyncs;           // a flow re-placed on the timeline
    uint32_t ring_jumps;        // pump blocks that did not continue the previous one
    uint32_t requests, refused, updates, stops, expired;
    uint32_t keepalives_rx;     // 13 37 from receivers
    uint32_t send_us_sum;       // time inside esp_eth_transmit
    uint32_t send_us_n;          // ... over this many timed sends (one in sixteen)
    uint32_t wake_gap_max_us;   // longest time between two wakes of the sender (nominal 250)
    uint32_t isr_gap_max_us;    // longest time between two timer interrupts (nominal 250)
    uint32_t wake_latency_max_us; // longest timer interrupt -> task running
    uint32_t wake_rescues;      // wakes still unanswered one period later (must stay 0)
    uint32_t pass_max_us;       // longest single pass of the sender
    uint32_t send_max_us;       // longest single esp_eth_transmit
    uint32_t burst_max;         // most packets one wake had to send for one flow
} aoip_tx_stats_t;

esp_err_t aoip_tx_start(void);          // the audio task (pump + sender); no address needed
esp_err_t aoip_tx_start_server(void);   // the flow server; after the address is known

// From the pump, once per tick: `nframes` of host playback (S24_3LE, AP_NTX
// channels), or NULL for silence. `now` is the PTP sample index of this tick.
void aoip_tx_write(const uint8_t *le24, uint32_t nframes, uint64_t now);

void aoip_tx_silence_to(uint64_t now);                                      // host not playing
void aoip_tx_write_at(const uint8_t *le24, uint32_t nframes, int64_t idx);   // from the USB ISR

void aoip_tx_get_stats(aoip_tx_stats_t *out);
int  aoip_tx_describe(char *out, int cap);      // one line: every flow, its packets and errors

// How far ahead of nominal (timestamp + fpp) packets are sent. Bench knob.
void     aoip_tx_set_lead_us(uint32_t us);
uint32_t aoip_tx_get_lead_us(void);

// What the channel records advertise.
uint32_t aoip_tx_latency_ns(void);
uint16_t aoip_tx_fpp_max(void);
void     aoip_tx_channel_name(uint16_t ch1, char *out, uint32_t cap);   // "01".."16"

// Peak per transmit channel (what the host plays) since the last call, 24-bit magnitude.
void aoip_tx_take_peaks_hb(uint32_t out[AP_NTX]);

#endif // AOIP_TX_H
