# USB16 — 16x16 USB Audio <-> AoIP bridge on an ESP32-P4

A Waveshare ESP32-P4-ETH that is a class-compliant **16-in / 16-out USB sound
card** (UAC2, 32 bit) on one side and a **Dante-compatible AoIP device** with
16 transmit and 16 receive channels on the other. No driver on the computer,
no virtual soundcard, no licensed module. Target rate **96 kHz**; 48 kHz also runs.

> Not affiliated with, authorized by, or approved by Audinate. "Dante" is
> Audinate's trademark; the protocol is undocumented and everything here comes
> from public reverse-engineering work and bench captures. Bench and research use.

This project grew out of the 8-channel DAC receiver in `../esp32p4-aoip-rx`:
same network receiver, PTP and control plane, with the DAC replaced by the USB
host and a transmitter added. `CLAUDE.md` is the working notebook (rules,
lessons, open work); this file is the overview.

## Status (2026-12-01)

Bench: board <-> a Prodigy card that loops its Dante inputs to its outputs,
Linux host, 96 kHz, all 16 channels both ways (24 000 packets/s each way).

| | |
|---|---|
| Loop test, 5 minutes, 16 channels | bit-exact: 0 bad samples of 461 million, 0 slips |
| Our packets at the receiver | at most 0.43 ms after their timestamp; 0 missed (we advertise 0.5 ms) |
| The receiver's packets at us | 0 missed, 0 late (receive latency 0.5 ms) |
| CPU | core 0 (receive) 27 %, core 1 (USB + transmit) 44 % |

Transmit flows:

- **Unicast**, one flow per receiver request. With the device latency below
  1 ms: up to 4 flows of small packets (what a 16-channel card asks for). At
  1 ms or more: up to 16 flows with packets of up to 0.5 ms, e.g. one per
  loudspeaker. The total is capped at 34 000 packets per second.
- **Multicast**, up to 4 flows of 8 channels that any number of receivers can
  join (`tools/mcast.py`, or the controller's "create multicast flow").

Device-added latency:

| direction | delay |
|---|---|
| USB -> network | about 0.6 ms (`TX_DELAY`), then the receiver's latency (at least the 0.5 ms we advertise) |
| network -> USB | the receive latency setting (default and minimum 0.5 ms) plus 0.13–0.25 ms |

These figures follow from the design and the regulated levels; a round-trip
measurement with a single clock has not been made yet.

macOS (checked 2026-12-09): the sound card works out of the box, the USB
network adapter is recognised without a driver, and Dante Controller on the
Mac finds and controls the device through that adapter and shows all 16
transmit channels. No loop test or
latency measurement on macOS yet.

Not verified: Windows hosts,
runs longer than ten minutes, 48 kHz since the USB rework.

## Hardware

- Waveshare ESP32-P4-ETH (ESP32-P4, IP101 PHY, 100 Mbit/s, PSRAM in package).
- **Two USB connections:** the USB-C port is only the console and flashing
  (CH343). Audio uses the P4's high-speed OTG port on its own connector.
- Chip revision v1.x builds by default; v3 needs the `p4v3` defaults, as in
  the DAC8 project.

## Build and flash

```bash
. ~/esp/esp-idf-v5.5.6/export.sh
idf.py build
idf.py -p /dev/ttyACM0 flash
python3 tools/monitor.py --seconds 30     # console at 115200; never `idf.py monitor`
```

After boot the board locks to PTP (about 20 s), then brings its subscriptions
back up; allow about 90 s before judging audio.

## How it works

```
        core 0                                   core 1
 EMAC ──emac_rx──► receive ring ──────────► USB interrupt: capture packet (11/12/13 frames)
        zero-copy, decoded in place          USB interrupt: playback packet ──► transmit ring
                                             audio task, every 250 us: send due packets ──► EMAC
 PTP disciplines the EMAC's clock; that clock is the device's sample clock.
```

- **One clock.** There is no audio PLL and no sample-rate conversion. The
  PTP-disciplined EMAC clock defines an absolute sample index, and all audio is
  placed on that timeline. Both USB endpoints are asynchronous; the host is
  steered through the feedback endpoint.
- **No USB-side buffer.** Each host packet is handled in the USB interrupt:
  playback packets go straight into the transmit ring at the clock's index,
  capture packets are cut straight from the receive ring at `now − latency`.
  Feedback is a PI regulator on (write position − clock).
- **Network.** Receivers ask our flow server (port 4455) for flows; packets are
  built from a header template and handed directly to the EMAC, bypassing lwIP.
  Received audio is decoded in the EMAC receive task before lwIP sees it.
- **Control plane** (discovery, routing, latency, sample rate, web page,
  signed firmware update) is the DAC8's.
- **Web page**: `http://n-series-usb16-XXXXXX.local/` (XXXXXX = the last
  three bytes of the MAC) -- the same name under the AVB16 firmware, and it
  does not change with a rename; the device name stays the name Dante
  Controller shows (since 1.1.0).
- **Web page firmware choice** (since 1.0.3): AoIP (products `usb16` /
  `usb16v3`) or AVB / Milan (`avbusb16` / `avbusb16v3`, the AVB16 firmware in
  `../esp32p4-avb-usb16`, which has the same page). Both accept each other's
  signed image, so the board switches without USB. A new image is confirmed
  after 60 s and one visit of its page. Releases: `tools/release.sh "notes"`
  writes `dist/usb16*/`.
- **USB network adapter** (since 1.1.0, on by default; switch on the web
  page, which restarts the device): next to the sound card the computer gets a
  network adapter (CDC-NCM, the operating system's own driver), so Dante
  Controller and the web pages (with their firmware update) work through the
  USB cable alone. It carries only ARP and IPv4 that is unicast, broadcast or
  224.0.0.x (mDNS, device info, heartbeat) -- no audio flows, no PTP, no other
  multicast, no IPv6 -- at most 10 Mbit/s each way; this device's own control
  plane and page included. The computer's address on it is this device's MAC
  with the locally administered bit set; USB product id 0x4017 with it, 0x4016
  without. The AVB16 firmware has the same adapter for Hive (AVDECC + IPv4).

One sample rate per boot: the network's. It is chosen in the controller, stored
in flash, and the USB device re-enumerates at the new rate after the restart.

## Things that had to be changed underneath

The stock ESP-IDF Ethernet driver and TinyUSB could not carry this load, so the
project keeps patched copies in `components/` (search for `N-Series USB16 PATCH`):

- `esp_eth`: zero-copy receive through the non-cached memory view, receive
  interrupt coalescing, transmit without cache syncs, the PTP transmit
  timestamp collected outside the transmit lock, receive task pinned to core 0.
  In `main/eth_ts.c`: whole-frame transmit buffering.
- `espressif__tinyusb`: buffer-DMA with the periodic-transfer option (driver
  files from v0.21.0.6), packet hooks for the direct path, playback endpoint
  re-armed before its packet is processed.

The reasons and the measurements behind each are in `CLAUDE.md`.

## Testing

`tools/looptest.py` plays a random signal on all 16 channels and records all
16; `tools/loopan.py` compares the two files bit for bit and reports dropouts
and slips; `tools/prodigy_hb.py` listens to a device's heartbeat for the
latency and missed-packet counts it measures on its receive flows;
`tools/txtest.py` makes the PC act as a receiver. The board prints a status
block every 5 s and answers on UDP 7779 with all counters.

## Layout

| path | |
|---|---|
| `main/aoip_tx.c` | audio task, transmit ring, flow server |
| `main/audio_out.c` | USB glue, packet hooks, feedback regulator |
| `main/jitterbuf.c`, `main/aoip_rx.c` | receive ring and packet decode |
| `main/media_clock.c` | timeline, latency, the interrupt-safe clock |
| `main/eth_ts.c`, `main/ptpv1.c`, `main/ptp_servo.c` | Ethernet, PTP |
| `main/aoip_arc.c`, `aoip_info.c`, `aoip_mdns.c`, `subscriber.c` | control plane |
| `components/esp_eth`, `components/espressif__tinyusb` | patched driver copies |
| `tools/` | console, test and signing scripts |
