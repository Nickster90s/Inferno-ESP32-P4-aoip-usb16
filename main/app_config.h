// Board, stream geometry and tunables for the 16x16 USB (UAC2) <-> AoIP bridge.
//
// Target: Waveshare ESP32-P4-ETH. No DAC, no I2S: the audio clock is the PTP
// time and the host follows it through the USB feedback endpoint.
//
// This file started as the DAC8 receiver's (../esp32p4-aoip-rx). What is left
// applies here; values that cite the FPGA bench were learned there. Do not
// "tidy" a value without reading its comment first.

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

// ---------------------------------------------------------------------------
// Stream geometry
// ---------------------------------------------------------------------------

#define AP_NCH              16          // 16 receive channels -> USB capture
#define AP_BITS_PER_SAMPLE  24          // NATIVE encoding (descriptor / mDNS "enc"); the live one is rate_enc_bits()
#define AP_ENC_DEFAULT      24          // wire encoding until the controller sets PCM 32 (NVS)

// ---------------------------------------------------------------------------
// SAMPLE RATE -- one per boot
// ---------------------------------------------------------------------------
//
// 48 or 96 kHz, the same for the network and for USB (the USB descriptor
// offers exactly the rate the device is running at). Precedence at boot:
//
//     -DSAMPLE_RATE=... (pins it)  >  NVS "rate" (set from the controller,
//     takes effect after the restart it triggers)  >  AP_RATE_DEFAULT
//
// A rate change tears down every subscription and re-anchors the media clock
// anyway, and devices in different clock domains cannot subscribe to each
// other at all, so "one rate per boot" costs nothing.

#define AP_RATE_48K         48000
#define AP_RATE_96K         96000

#ifndef AP_RATE_DEFAULT
# ifdef AP_SAMPLE_RATE
#  define AP_RATE_DEFAULT   AP_SAMPLE_RATE      // -DSAMPLE_RATE pins it
#  define AP_RATE_PINNED    1
# else
#  define AP_RATE_DEFAULT   AP_RATE_96K
# endif
#endif
#ifndef AP_RATE_PINNED
# define AP_RATE_PINNED     0
#endif

// Sync LED (sync_led.c): GPIO -> resistor (~1 k) -> LED -> GND. On = PTP and
// media clock locked. -1 = no LED. Keep it off the strapping pins (GPIO34..38)
// and the Ethernet pins (28..31, 34, 35, 49, 50, 52).
#define AP_PIN_SYNC_LED     15

// ---------------------------------------------------------------------------
// Buffers are sized for the FASTEST rate and under-filled at the slower one
// ---------------------------------------------------------------------------

#define AP_RATE_MAX         AP_RATE_96K

// Frames per packet we REQUEST from a transmitter: rate / AP_BLOCKS_PER_S
// (16 at 48 kHz, 32 at 96 kHz = 0.33 ms). The transmitter may give less: a
// Prodigy at 96 kHz caps it at 8, i.e. 12 000 packets/s per 8-channel flow.
// (runtime: rate.h, rate_get()->fpp)
#define AP_BLOCKS_PER_S     3000

// Channels carried in one flow. AoIP's limit, and what real transmitters
// advertise (nchan=8, FPGA project firmware/mdns.c build_txt_chan).
#define AP_MAX_CH_PER_FLOW  8
#define AP_MAX_FLOWS        6       // 16 ch = 2 flows per transmitter, plus make-before-break spares

// ---------------------------------------------------------------------------
// Latency
// ---------------------------------------------------------------------------

// Receive latency: how far behind the PTP timeline the capture side reads the
// ring. A packet stamped T must have arrived by T + latency.
//
// 0.5 ms, measured against a Prodigy at 96 kHz (fpp 8): 5 minutes bit-exact,
// and a packet was never less than 18 frames (0.19 ms) ahead of the read
// position in that run or in a 10-minute one (status line "tightest margin").
// It is also the minimum the controller may set (rate.c). If "partial-late
// frames" ever counts, raise it to 750 here or from the controller. NVS
// overrides this default once the controller has set a value.
#define AP_LATENCY_US_DEFAULT   500
#define AP_LATENCY_US_MAX       10000

// ---------------------------------------------------------------------------
// Jitter buffer
// ---------------------------------------------------------------------------

// Ring depth in frames. MUST be a power of two.
//
// 2048 frames: 16 ch x 3 B = 96 KiB, 21 ms at 96 kHz, the same at both rates.
// It must stay in internal SRAM (jitterbuf.c asks for MALLOC_CAP_INTERNAL):
// PSRAM access latency in the USB interrupt is jitter this design avoids.
#define AP_RING_FRAMES      2048
#define AP_RING_MASK        (AP_RING_FRAMES - 1)

// A packet whose timestamp is further ahead than this is rejected rather than
// written. Without it a single corrupt timestamp scribbles over the whole ring.
#define AP_FUTURE_GUARD_FRAMES  (AP_RING_FRAMES / 2)

// ---------------------------------------------------------------------------
// Pins -- Waveshare ESP32-P4-ETH
// ---------------------------------------------------------------------------

// Ethernet -- see sdkconfig.defaults. IP101 on RMII, MDC/MDIO below.
#define AP_PIN_ETH_MDC      31
#define AP_PIN_ETH_MDIO     52
#define AP_PIN_ETH_REF_CLK  50      // 50 MHz IN from the board's oscillator
#define AP_PIN_ETH_PHY_RST  -1      // not wired on this board
#define AP_ETH_PHY_ADDR     1

// ---------------------------------------------------------------------------
// Media clock
// ---------------------------------------------------------------------------

// How often the media clock is looked after (anchor, PTP steps), per second.
#define AP_MCLK_UPDATE_HZ       10

// Bound on the crystal error taken from the PTP servo (media_clock.c): a
// crystal further off than 200 ppm is broken, not trimmed.
#define AP_MCLK_FF_PPB_MAX      200000

// ---------------------------------------------------------------------------
// Identity
// ---------------------------------------------------------------------------

// Letters, digits and "-" only: Dante Controller's Rename Device field
// (DeviceNameDocument) refuses any other character and then stays EMPTY.
#define AP_DEFAULT_NAME     "N-Series-USB16"

// ---------------------------------------------------------------------------
// Task layout
// ---------------------------------------------------------------------------
// Core 0: Ethernet receive (emac_rx decodes audio in place), audio keepalives,
//         PTP, and the hand-over of other frames to lwIP.
// Core 1: the audio task (USB clock + AoIP transmit), the USB interrupt, lwIP,
//         mDNS, ARC, flow server, telemetry, console.
//
// Do not move a control-plane task to core 0.

#define AP_CORE_AUDIO       0
#define AP_CORE_CONTROL     1
// NOT core 1 for aoip_rx / ptpv1: above lwIP's tcpip thread (18) on the SAME
// core, select() reported a socket readable that tcpip had not finished
// delivering, recvfrom() found nothing, and the loop spun -- tcpip starved,
// task watchdog on IDLE1, audio gone. On core 0 they run alongside tcpip.

// The audio/transmit task (core 1) must be STRICTLY above every task on either
// core, and the Ethernet receive task above everything else on core 0: a task
// on core 1 that inherits a core-0 task's priority through an lwIP mutex must
// still be below the audio task. See aoip_tx_start() for what happens if not.
#define AP_PRIO_TX          24      // aoip_tx, core 1
#define AP_PRIO_EMAC_RX     23      // emac_rx, core 0
#define AP_PRIO_RX          21      // aoip_rx; its keepalive task runs at +1
#define AP_PRIO_PTP         20
#define AP_PRIO_NET_IN      19      // hands non-audio frames to lwIP for emac_rx (core 0), just above tcpip
#define AP_PRIO_CONTROL     5
#define AP_PRIO_USBNIC      5       // USB network adapter (usbnic.c), core 1


// ---------------------------------------------------------------------------
// Compile-time sanity
// ---------------------------------------------------------------------------
#include <assert.h>

// jitterbuf.c masks with AP_RING_MASK; a non-power-of-two silently corrupts.
static_assert((AP_RING_FRAMES & (AP_RING_FRAMES - 1)) == 0,
              "AP_RING_FRAMES must be a power of two");

#endif // APP_CONFIG_H
