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
// Flow slots: up to 16 unicast flows plus the multicast flows.
//
// HOW MANY UNICAST FLOWS depends on the device latency setting (the one the
// controller sets): below 1 ms we advertise 0.5 ms and small packets (167 us),
// and 4 flows of those are what core 1 carries; at 1 ms and above we advertise
// 1 ms and packets of up to 0.5 ms, and allow 16 flows -- one per loudspeaker.
// Either way the total packet rate is bounded (AP_TX_PPS_BUDGET), because a
// receiver, not we, picks the packet size.
#define AP_TX_MAX_MCAST     4
#define AP_TX_MAX_UNICAST   16
#define AP_TX_MAX_FLOWS     (AP_TX_MAX_UNICAST + AP_TX_MAX_MCAST)
#define AP_TX_PPS_BUDGET    34000       // 16 x 2000; or 4 x 6000 + one multicast flow (a receiver that moves
                                        // to multicast gives up its unicast flows, which makes room for the next)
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

// From the pump, once per tick: `nframes` of host playback (S32_LE, AP_NTX
// channels), or NULL for silence. `now` is the PTP sample index of this tick.
void aoip_tx_write(const uint8_t *le32, uint32_t nframes, uint64_t now);

void aoip_tx_silence_to(uint64_t now);                                      // host not playing
void aoip_tx_write_at(const uint8_t *le32, uint32_t nframes, int64_t idx);   // from the USB ISR

void aoip_tx_get_stats(aoip_tx_stats_t *out);
// Wake gaps > 1 ms and rescues (with the task core 1 ran) since the last call; 0 = none.
int aoip_tx_stall_report(char *out, int cap);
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

// Unicast flows allowed right now: 4 below 1 ms device latency, 16 from 1 ms.
uint32_t aoip_tx_max_unicast(void);

// MULTICAST FLOWS ("bundles"). Created and deleted by the controller (ARC
// 0x2201 / 0x2202), kept in NVS, advertised as _netaudio-bund records; a
// receiver that subscribes to a channel which is in a bundle joins the group
// instead of asking for a flow of its own, so any number of receivers cost
// the same.
typedef struct {
    uint16_t id;                        // the controller's flow id, 1..
    uint8_t  nch, ch[AP_MAX_CH_PER_FLOW];   // 1-based tx channel per slot, 0 = empty
    uint32_t ip;                        // group address, host order
    uint16_t port, fpp;
} aoip_tx_mcast_t;
esp_err_t aoip_tx_mcast_create(uint16_t id, const uint8_t *ch, uint32_t nch);
esp_err_t aoip_tx_mcast_delete(uint16_t id);
int       aoip_tx_mcast_list(aoip_tx_mcast_t *out, int cap);
// Is tx channel ch1 in a bundle? Returns the bundle id (0 = no) and its slot, 1-based.
uint16_t  aoip_tx_mcast_of_channel(uint16_t ch1, uint16_t *slot1);

#endif // AOIP_TX_H
