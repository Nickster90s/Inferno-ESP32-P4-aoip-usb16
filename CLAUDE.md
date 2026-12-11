# USB16 — 16x16 USB Audio (UAC2) <-> AoIP bridge on an ESP32-P4

A Waveshare ESP32-P4-ETH that shows up on a computer as a 16-in / 16-out USB
sound card and on the network as a Dante-compatible ("AoIP") device with 16
transmit and 16 receive channels. USB is 32 bit (S32_LE); the network carries
PCM 24 or PCM 32, chosen in the controller. **96 kHz is the target** (48 kHz also
runs). Started 2026-12-01 as a copy of the 8-channel DAC receiver
`../esp32p4-aoip-rx` ("DAC8"); the DAC, I2S and APLL were removed and the USB
host took their place.

Talk to the user in **Dutch**. Code, comments and docs are English. The user
does not want "dante" in names — use **AoIP**. Not affiliated with Audinate;
bench and research use.

**The goal that decides every trade-off: low latency.** The user rejected a
7–9 ms round trip outright ("then I might as well use DVS; the DAC8 is much
faster"). Buffer depth is the enemy; CPU is spent to avoid it.

`README.md` is the overview for people; this file is the working notebook.

---

## Build, flash, watch

```bash
. ~/esp/esp-idf-v5.5.6/export.sh          # IDF v5.5.6; v5.5.0 cannot build newer chips
idf.py build
idf.py -p /dev/ttyACM0 flash               # CH343 on the USB-C port
python3 tools/monitor.py --seconds 30      # console, 115200 baud
```

- **Never use `idf.py monitor`** — it holds this board in reset. `tools/monitor.py`
  opens the port without touching DTR/RTS and does not reset the board.
- Console is **115200**. (`CONFIG_ESP_CONSOLE_UART_BAUDRATE=921600` in
  `sdkconfig.defaults` has no effect; reading at 921600 gives garbage.)
- After changing `sdkconfig.defaults`: `rm sdkconfig` before building, then
  check the value landed in the new `sdkconfig`. Kconfig silently ignores
  out-of-range values (see "Descriptor counts").
- Reboot without flashing: `esptool.py -p /dev/ttyACM0 --after hard_reset chip_id`.
- **On the Mac** (2026-12-09): console = `/dev/cu.usbmodem5B900389821`; run
  `python -u tools/monitor.py --port ...` (without `-u` a redirected log stays
  empty until the script ends). The Mac reaches the board through the USB
  network adapter (`en27`, link-local); after a restart macOS takes ~1-2
  minutes to give `en27` an address again. Updating over the web page:
  `tools/release.sh`, then `curl --data-binary @dist/usb16/N-Series-USB16-<v>.fw
  http://169.254.3.29/api/update`, and one `/api/status` after 60 s confirms it.
  The signing key came from the bench PC (`nick@192.168.2.157`,
  `~/claude/DANTE/esp32p4-aoip-usb16/.secrets/`).
- The IDF Python env has no numpy. Run the analysis scripts with `/usr/bin/python3`.
- Flows take ~60–90 s after boot to come back (PTP lock ~20 s, then channel
  lookup at 3 s per channel). Wait ~95 s after a flash before testing.
- There is **one board**. Subagents must not flash, build into this tree, or
  open `/dev/ttyACM0`.
- Git: `origin` = `git@github.com:Nickster90s/Inferno-ESP32-P4-aoip-usb16.git`, branch `main`. `.secrets/` holds the firmware signing key — never
  commit or publish it.

### The bench
- Board: ESP32-P4 rev v1.3, MAC `e8:f6:0a:e4:1d:02`, name `N-Series_USB16`,
  link-local `169.254.3.29` (can change), ALSA `hw:3,0` (check `/proc/asound/cards`).
- PC interface on the AoIP network: `enxc8a362edce63`, `169.254.125.223`.
- Two USB cables: USB-C = console/flash only; the P4's **high-speed port**
  (separate connector) = audio.
- Three Prodigy cards (`01-Prodigy1-32`, `02-…33-64`, `03-…65-96`), 96 kHz,
  each loops its Dante inputs 1:1 to its Dante outputs; TX channels are named
  `CH 1`…`CH 32`. `01-Prodigy1-32` is `169.254.143.65`. With the user's approval
  its inputs 1–16 are patched to `N-Series_USB16` `01`…`16`, and our inputs
  1–16 to its `CH 1`…`CH 16`. **Ask before repatching any other device.**
- Subscriptions are set by sending ARC `0x3010` to port 4440 with
  `../TerminalDanteControl/dantectl/proto.subscribe_request(seq, rx_ch, tx_name, tx_device)`.

### Test tools (`tools/`)
| script | what it proves |
|---|---|
| `looptest.py <secs> hw:3,0 <dir> [rate] [bits]` | plays a random S32_LE signal on all 16 channels and records all 16 (writes `play.raw`, `rec.raw`). bits 32 (default) = every bit random, for PCM 32 on the wire; **bits 24 = low byte 0, for PCM 24** (a 32-bit signal through a PCM 24 wire is never bit-exact) |
| `loopan.py <dir> <secs> [chans\|all] [rate] [bits]` | compares them in 5 s blocks (constant memory): dropout events, bad samples, **slips** (time, frames). Its dropout lengths are quantised to 32 samples — do not read meaning into 32/64/96 |
| `prodigy_hb.py <ip> <secs>` | listens to a device's heartbeat (224.0.0.233:8708): **its** measured latency per flow (0x8003, samples) and missed packets (0x8004). The only trustworthy view of how our transmit looks to a receiver |
| `txtest.py` | the PC acts as a receiver: requests flows on 4455, checks timestamps and a counter pattern bit-exactly. Tests USB→network without the Prodigy. A 5th flow overloads core 1 — do not run it on top of the Prodigy flows and trust the result |
| `txlead.py T<us>` / any byte | UDP 7779: set the send lead / dump all counters |
| `capcheck.py` | levels and zero runs of a raw 16-channel S32_LE capture |
| `rtl.c` (`gcc -O2 -o rtl tools/rtl.c -lasound`) | round-trip latency from ONE process (linked playback + capture), from the AVB16 tree: `rtl hw:3,0 96000 256 2 1 S32_LE [secs] [v]` -- not yet run on this device |
| `mcast.py <ip> create/delete/list/listen` | multicast transmit flows, as the controller would make them; `listen` counts a group's packets |
| `tx16.py <ip> <my ip> <rate> <flows> <fpp> <secs>` | the PC as N one-channel receivers: accepted flows, packet rate, timestamp steps |

Two traps: `aplay` and `arecord` as separate processes have **no defined
alignment** — the "loop delay" they show is not latency. And when summing a
"mismatches" column, a channel that failed to match at all prints a different
line and sums to 0; that produced a false "0 errors" once. `loopan.py` reports
`NO MATCH` explicitly.

A 10-minute run writes 2 × 2.7 GB of raw audio: keep the analysis block-wise
(an earlier version loaded it whole and the session's background job was
killed for memory), and delete the files afterwards.

Acceptance run: `looptest.py 120` + `loopan.py` + `prodigy_hb.py` alongside.
Good = 0 slips, Prodigy max latency well under its setting, missed counters
not moving.

---

## How it works

```
        core 0                                   core 1
 EMAC ──emac_rx (24, pinned)──► jitter ring ──► USB interrupt: cut an 11/12/13-frame
        zero-copy peek, decode                    IN packet at now − latency
                                                 USB interrupt: file each OUT packet in
 PTP (ptpv1, 21) disciplines the                  the TX ring at the clock's index ──┐
 EMAC's own clock = THE device clock                                                 │
                                                 aoip_tx task (23), every 250 us:    │
 gptimer ISR  (250 us) wakes aoip_tx              publish the fast clock, then send ◄┘
                                                   every packet that is due ──► EMAC
                                                 lwIP tcpip (18), control plane (5)
```

- **One clock.** There is no audio PLL. `mclk_now_samples()` (`media_clock.c`)
  converts the EMAC's PTP time to an absolute sample index; everything is
  placed on that timeline. Both USB endpoints are asynchronous: the host follows
  us through the feedback endpoint.
- **The direct USB path** (`audio_out.c`): there is **no USB-side FIFO** while
  streaming. Two hooks patched into TinyUSB's audio class run in the USB
  interrupt: `tud_audio_rx_packet_isr` files each host packet in the TX ring at
  index `Wh`, which follows the clock; `tud_audio_tx_packet_isr` cuts the next
  capture packet out of the receive ring. The interrupt cannot read the EMAC,
  so the audio task publishes the offset between PTP samples and `esp_timer`
  every 250 us (`mclk_fast_publish` / `mclk_fast_now_q8`, `media_clock.c`).
- **Feedback** is a PI regulator on `level = Wh − now` (target 0), once per
  millisecond, written with `tud_audio_n_fb_set` (TinyUSB's method is
  DISABLED). The level is the integral of (host rate − our rate), so nothing
  has to be kept half full. Kp 32 LSB/frame, Ti ≈ 4 s; it holds within
  −2..0 frames and settles on the host's clock offset (seen: +55..+85 ppm).
- **Receive** (`aoip_rx.c`, `jitterbuf.c`): packets are written straight into
  the ring slot of their timestamp, stored as the USB side wants them (S32_LE; PCM 24 gets a zero low byte).
  The capture hook reads at `now − latency` and zeroes what it read. With the
  host not capturing, `audio_out_pump()` reads and discards to keep the position.
- **Transmit** (`aoip_tx.c`): a packet stamped T carries ring index
  `T − TX_DELAY` and is sent when `now + lead ≥ T + fpp`. With the host not
  playing, the pump zero-fills the ring up to now. Receivers ask for flows on port 4455
  (request `0x0100`, stop `0x0101`, update/keepalive `0x0102`); a flow is keyed
  on (peer, destination ip, destination port); the same socket again is a
  refresh. Flows leave from source port 14400, which also swallows receivers'
  keepalives.
- `audio_out_pump()` runs inside the sender task on purpose (see the rules below).
- **Control plane** is the DAC8's: `aoip_arc.c` (4440), `aoip_info.c` (8700/8702,
  heartbeat 8708), `aoip_mdns.c` (plus one `_netaudio-chan` record per transmit
  channel, `"NN@device"`, SRV → 4455), `subscriber.c` + `flows_client.c` +
  `chan_resolve.c` for our receive flows.

### Files that matter
| file | role |
|---|---|
| `main/aoip_tx.c` | audio task (pump call + sender), TX ring, flow server |
| `main/audio_out.c` | TinyUSB glue, the two packet hooks, the feedback regulator, `audio_out_pump()` |
| `main/jitterbuf.c` | receive ring |
| `main/aoip_rx.c` | packet decode (runs in emac_rx), keepalives to transmitters |
| `main/eth_ts.c` | EMAC bring-up and tuning (`rx_hold_not_flush()` is where MAC registers are set and re-set after every restart), zero-copy `audio_peek`, raw transmit |
| `main/media_clock.c` | timeline, latency (configured / floor / effective), anchor |
| `main/audio_format.h`, `main/tusb_config.h` | USB sizes, FIFO target, DMA switches |
| `main/app_config.h` | channel counts, ring size, default latency. Many comments are DAC8 leftovers (I2S, PCM1690, DMA depth) |
| `main/linker.lf` | audio files run from RAM |
| `main/main.c` | start order and the 5 s status lines |
| `components/esp_eth` | **patched copy** of the IDF driver — search `N-Series USB16 PATCH` |
| `components/espressif__tinyusb` | **patched copy**; dcd/option files from espressif/tinyusb v0.21.0.6, rest 0.21.0.1 |

### Numbers (96 kHz; 1 frame = 10.4 us, 12 frames = one USB microframe)
| | value | where |
|---|---|---|
| USB-side buffering while streaming | none (direct path); TinyUSB FIFOs unused | `audio_out.c` |
| Playback level target | 0 frames (write head = clock) | `tud_audio_rx_packet_isr` |
| Capture packet | 11 / 12 / 13 frames, 1.5 frames hysteresis | `tud_audio_tx_packet_isr` |
| Sender / clock-publish period | 250 us (GPTimer, interrupt level 3, core 0) | `aoip_tx.c`, `PUMP_HZ` |
| Priorities | aoip_tx 24 (core 1) > emac_rx 23 > aoip_ka 22 > aoip_rx 21 > ptp 20 > net_in 19 (core 0) | `app_config.h` |
| TX_DELAY | 60 frames = 0.625 ms (lead + one packet + 0.25 ms) | `tx_delay_frames()` |
| Latency we advertise on our TX channels | 0.5 ms, or 1 ms when the device latency is set to 1 ms or more (a receiver plays at max(own, this)) | `aoip_tx_latency_ns()` |
| Unicast TX flows / largest packet offered | 4 flows, 167 us below 1 ms device latency; 16 flows, 0.5 ms packets from 1 ms; always at most 34 000 packets/s in total | `aoip_tx_max_unicast()`, `aoip_tx_fpp_max()`, `AP_TX_PPS_BUDGET` |
| Multicast TX flows | up to 4, 8 channels each, 167 us packets, group 239.255.x.y:4321 | `aoip_tx_mcast_*`, `tools/mcast.py` |
| Send lead | 24 frames = 0.25 ms, max 0.3 ms | `s_lead_frames` |
| Receive latency default | 0.5 ms (also the minimum; NVS overrides) | `AP_LATENCY_US_DEFAULT`, `rate.c` |
| Receive ring / TX ring | 2048 frames S32_LE (128 KiB) / 512 frames in wire order, rows sized for PCM 32 (32 KiB), internal RAM. A 64 KiB TX ring did NOT fit next to the 128 KiB ring (boot abort, ESP_ERR_NO_MEM; 1.1.0 had 90 KB free with 96 + 48 KiB) | `AP_RING_FRAMES`, `TXR_FRAMES` |
| Wire encoding | PCM 24 (default) or 32, NVS `rate/enc`, latched at boot | `rate_enc_bits()` (`rate.c`) |
| EMAC descriptors | 48 RX, 20 TX, 1600-byte buffers | `sdkconfig.defaults` |
| RX interrupt watchdog | 44 (~62 us) | `eth_ts.c` |

Device-added latency now: about **0.6 ms** USB→network (TX_DELAY), and one to
two USB microframes (**0.13–0.25 ms**) on top of the receive latency setting
(0.5 ms) network→USB. The Prodigy (own setting 0.5 ms) runs our flows at
0.5 ms. Derived from the design and the regulated level, not yet measured
with one clock.

### Measured state (2026-12-02, through the Prodigy, 16x16 @ 96 kHz)
- **Settings: advertise 0.5 ms, receive 0.5 ms.** 5-minute loop: all 16
  channels bit-exact, 0 bad samples of 460.8 million, 0 slips; the Prodigy
  sees our packets at most 0.43 ms after their timestamp, 0 missed; we miss 0
  of its packets, 0 late.
- Receive margin (status line "tightest margin": frames a packet is ahead of
  the read position; 48 = the whole 0.5 ms): never below 18 in that run, 19
  in a 10-minute run. At 0.75 ms it was never below 42 of 72 in 20 minutes --
  the fallback if "partial-late frames" ever counts.
- Audio task wake gap: at most ~350 us (it was up to 890 us once per 5-25
  minutes before the priority fix, see "Tasks").
- Load: 24 000 packets/s each way. Core 0: emac_rx 27 %. Core 1: aoip_tx 44 %
  while USB streams (36 % with USB idle), which includes the USB interrupt's
  time. A send costs 3.9 us. (Before the word-wise receive and the transmit
  batch: 41 % / 58 % / 7.9 us.)
- What peers ask for: the Prodigy requests **4 flows × 4 ch, fpp 16** from us
  and refreshes by repeating the request. We request 2 flows × 8 ch from it and
  it caps fpp at **8** at 96 kHz (12 000 packets/s per flow).

---

## Rules that were paid for

### Tasks, cores, priorities
- **`emac_rx` must be pinned** (`ETH_MAC_FLAG_PIN_TO_CORE`, set in `eth_ts.c`;
  the driver pins to the creating core = core 0). Unpinned, at priority 24 it
  hopped to core 1 and held the audio task off ~1 ms. That was *the* cause of
  dropouts at the Prodigy, after hours of chasing other suspects.
- **The audio task (`aoip_tx`, core 1) is priority 24: strictly above every
  task on EITHER core** (`AP_PRIO_TX`; emac_rx 23, aoip_ka 22, aoip_rx 21,
  ptp 20). Highest on its own core is not enough. lwIP guards its pools with
  one mutex (`SYS_ARCH_PROTECT`), shared by socket users on core 1 and emac_rx
  on core 0. When emac_rx (then 24) blocked on it, the holder (usually
  `tx_flows` in `select()`, priority 5) inherited 24; on giving the mutex back
  it dropped to 5 but **IDF's SMP kernel does not reschedule there**
  (`xQueueGenericSend` only yields if the woken task belongs on this core and
  ignores the disinheritance's "yield required"). A priority-5 task then kept
  core 1 with the audio task ready: wake gaps of 0.5-0.9 ms, once per 5-25
  minutes -- the reason 0.5 ms latency would not hold. Any new core-0 task
  that uses sockets must stay below `AP_PRIO_TX`.
- Safety net: the tick interrupt asks core 1 to reschedule when a wake is
  still unanswered one period later (`rescued` on the tx status line; it must
  stay 0 -- a count means the above has found another way in).
- **The 250 us tick is a GPTimer, not an esp_timer.** The ISR-dispatch
  esp_timer lost an alarm outright in 2 of 7 boots (within 2 minutes of
  start-up; core 0 idle, no interrupt for 100 ms until mDNS's 100 ms timer
  came due, then ~400 callbacks replayed). 100 ms of audio gone each way.
- Do not reintroduce a
  separate pump task: at 1 ms above the sender it held it off 0.36 ms a tick.
- Core 0 belongs to receive. Never pin emac_rx to core 1; never put
  socket-using audio tasks on core 1 above tcpip (18) — inherited DAC8 rules.
- Idle-task watchdog on core 0 is **off** by design: its register dump stalls
  **both** cores ~100 ms.
- Diagnostics must not disturb audio: `uxTaskGetSystemState()` suspends the
  scheduler and cost the pump ~9 ms per call. The status task uses
  `vTaskGetInfo()` per task, runs at priority 1 on core 1.
- To find who is holding a core: from an ISR on the other core, sample
  `xTaskGetCurrentTaskHandleForCore()` and its priority
  (`uxTaskPriorityGetFromISR`), the victim's `eTaskGetState()`, and core
  state through `esp_ipc_isr_call_blocking()` (runs on the other core above
  critical sections: `mepc`, `port_uxCriticalNesting`, `port_uxInterruptNesting`,
  the pending-yield register). Take several looks 40 us apart: one look per
  tick always landed in the USB interrupt, because tick and microframe run
  almost in step, and that sent the hunt after the wrong suspect for a while.
  "Task ready, lower task running, no yield pending" = a missed reschedule.

### Flash writes stop the chip (2026-12-09)
- **Every flash write or erase stops both cores and every interrupt that is
  not in IRAM** (cache off; flash auto-suspend is not supported on the P4 in
  IDF 5.5, and the flash is a GD part). Measured while patching in Dante
  Controller with 1.2.1: NVS rewrote the 1536-byte subscription blob per
  channel, 10-47 ms each -- USB, sender and receive stopped, the DAC8 fed from
  us played late packets, once the Mac's playback endpoint stayed dead.
- **Subscriptions live in a log in raw flash** (`substore.c`): the last
  64 KiB of the 16 MB, outside the partition table (all four firmwares end
  at 0x620000; checked at boot). 128-byte records, newest wins, two halves;
  erasing only at boot. A patch is stored 2 s after the last change
  (`SAVE_QUIET_MS`), one record per changed channel, ~0.5 ms stall each.
  Migrated from NVS on the first boot (NVS left as it was).
- **The 250 us tick interrupt must run on core 1, the sender's core**
  (`tick_setup()` from `tx_task`). On core 0 the sender was lost for up to
  11.6 s: a flash write begun on core 1 suspends core 1's scheduler; core 0
  resumes first, and a tick in that window parks the sender on core 0's
  `xPendingReadyList` (IDF FreeRTOS `vTaskGenericNotifyGiveFromISR` uses the
  CURRENT core's list for a task pinned to the other), which only core 0's
  next `xTaskResumeAll()` drains -- the next flash write. **Any ISR that
  wakes a task pinned to the other core has this hole.**
- **Lost USB playback packets must not move the write head back**
  (`tud_audio_rx_packet_isr`): a stall loses host packets without a trace;
  the head is now pushed along the clock over the missing packets. Before,
  it lagged ~48 frames and the sender sent silence until the regulator
  caught up: ~200 ms per 0.5 ms stall.
- Still stalling: other NVS writes (latency, rate, encoding, multicast flows,
  USB adapter switch) and the OTA confirmation (otadata erase, 24 ms, once
  per update). Moving them to the store is open.

### ESP32-P4 cache and memory
- Internal RAM is behind an L1 cache; DMA memory has a **non-cached alias at
  address + 0x40000000** (`CACHE_LL_L2MEM_NON_CACHE_ADDR`). The driver patches
  read/write descriptors and frames through it.
- `esp_cache_msync()` costs ~4.6 us per call. The stock driver used 3–4 per frame.
- **Never call `cache_hal_invalidate_addr()` directly.** The cache-sync
  registers are shared by both cores and only `esp_cache_msync()` takes the
  lock. Doing it killed receive within seconds.
- Byte-wise reads from the non-cached alias are slow (decoding in place cost
  7 us more than copying first). Copy word-wise once, then work in cached memory.
- Mixing cached and non-cached access to descriptors is safe only because the
  cached paths invalidate before every read and write back after every write,
  and descriptors are one 64-byte cache line each.
- Internal heap is small (~60 KB free). PSRAM is on for allocations > 1 KB.
  Everything on the audio path must ask for `MALLOC_CAP_INTERNAL` by name.
  Large static buffers do not fit `.bss` — allocate them.
- When internal RAM ran out (7 KB free) the symptom was mDNS answers without
  an address, not an error.

### Ethernet (EMAC)
- **emac_rx must never call lwIP.** `esp_netif_receive()` allocates a pbuf
  under lwIP's pool mutex; with a priority-5 holder on core 1 emac_rx blocked
  until that task got to run, which is only in the gaps the audio task
  leaves. Receive then advanced one frame per 250 us for ~2 ms and audio
  frames arrived 0.5 ms late (2 events per 5-10 minutes; they were exactly
  whole seconds apart because the trigger was other devices' once-a-second
  multicast). Non-audio frames now go through a queue to `net_in` (priority
  19, core 0), which was seen blocked for up to 1.26 ms -- harmlessly.
- Audio receive is decoded WORD-WISE from the uncached DMA buffer into the
  ring (`jb_write_be24_words`): nine header words, then 3 loads / 3 stores
  per 4 samples. Only for flows on 4n consecutive channels starting at a
  multiple of 4 (`fastw`); a flow's first packet, odd maps and odd sources
  take the copying path (`fast_input`). The transform was checked against the
  byte loop on the PC with random data before it went on the board.
- Transmit: one take of the driver mutex per pass
  (`eth_ts_raw_tx_begin/_locked/_end`), packets built from runs of
  consecutive channels (`tx_flow_t.run`). The Prodigy asks for 4-channel
  flows starting at channels 2, 6, 10 and 14 (one wraps to 1), so nothing on
  the transmit side is word aligned: build cached, one copy to the DMA buffer.
- **The MAC's PTP time is two registers; `eth_ts_get_time()` reads twice.**
  A read across the second boundary came back one second early (~once per
  1-2 minutes at 4000 reads/s is what the counter shows; `ptp reads across a
  second` on the status line). Unguarded, the sender re-placed every flow a
  second back and forth: the Prodigy reported 1000 ms flow latency and one
  missed packet per flow (`resync` +4 per event, with USB idle).
- **Transmit must be store-and-forward** (`tx_str_fwd = 1`, threshold 256).
  IDF's default starts sending after 64 bytes; with 24 000 frames/s arriving
  the TX DMA came up short mid-frame, frames were cut, 17 % of sends were
  refused — from the second the receive flows started, 0 before.
- The P4's **RX FIFO is 256 bytes**: RX store-and-forward is impossible, and RX
  frame flushing must stay disabled (`dis_flush_recv_frames`, a known lock-up).
- Stock receive cost 40 us/frame and saturated a core at 24 000 frames/s; the
  transmitter then dropped our flows for missing keepalives. Now: zero-copy
  peek + interrupt coalescing (`DisableInterruptOnComplete` on 7 of 8
  descriptors + `dmarintwdtimer`).
- The PTP Delay_Req path must not wait for its TX timestamp while holding the
  transmit mutex (`emac_esp_dma_tx_ts_collect()` does it afterwards). Audio
  frames carry no timestamp request.
- **Descriptor counts:** IDF's Kconfig range is 3..30. A larger value is
  silently replaced by the default. This project raises the range in its
  driver copy. (The DAC8's documented "64 RX descriptors" is really 20 — check
  `../esp32p4-aoip-rx/sdkconfig`.)
- A burst of catch-up packets is worse than late packets: send in rounds, one
  packet per flow, capped per wake.
- A Prodigy drops a flow after ~1 s without keepalive.

### USB network adapter (1.1.0, 2026-12-05, from the AVB16)
- `main/usbnic.c`: CDC-NCM next to UAC2 (interfaces 3+4, EPs 0x83 notif /
  0x03 / 0x84, PID 0x4017). Passes ARP + IPv4 unicast / broadcast / 224.0.0.x
  both ways, refuses the rest (`refused` + `last_refused` in /api/status).
  Hairpin into lwIP (`eth_ts_stack_inject`); lwIP's frames for the computer
  from a tap on its transmit (`esp_eth_netif_glue.c` patch); wire frames from
  a tap in `stack_input_inner` after audio and PTP. 10 Mbit/s token bucket,
  two 6 KiB ring buffers, NCM touched only in the USB task.
- **Create the rings in `usbnic_init()`**, before USB starts: the computer
  sends as soon as it enumerates, and here `usbnic_start()` runs only after
  the IP address -- the first 1.1.0 boot asserted in xRingbufferSend and the
  trial rolled back to AVB16 (the rollback worked as meant).
- EMAC filters: one GROUP entry for 224.0.0.x (`eth_ts_mac_group_add`, mask
  0x20; esp_eth patch skips covered addresses). Before, lwIP's joins took one
  entry each (duplicates included) and 239.255.255.255 got none.
- Tested 2026-12-05 over the adapter (`avb16-usb` on the bench PC, systemd
  .link by MAC): mDNS shows `_netaudio-arc` of both Prodigys, the
  Switchover and this device; ARC 0x1002 answered by all three (this one via
  the hairpin); a 764 KB web update went over it (AVB16 -> AoIP).
- Checked by the user 2026-12-09 on **macOS**: the adapter is recognised
  without a driver, and Dante Controller on the Mac finds and controls the
  device through it (no other network connection).

### USB (TinyUSB, DWC2)
- **A flash erase while the host streams killed USB playback** (until
  2026-12-05): the erase (~13 ms for 4 KiB) keeps the USB interrupt off; the
  RX FIFO is then left without room for one isochronous packet
  (GINTSTS.ISOODRP), every later OUT packet is dropped (PTI reports it as a
  failed transfer) and control transfers time out a minute later -- the host
  loses the device. It struck when a new firmware confirmed itself (rollback
  otadata write) during playback. Fix in `dcd_dwc2.c` (`N-Series AVB16
  PATCH`): 16 drops in a row with ISOODRP set -> flush the RX FIFO; ~2 ms of
  audio lost. Short flash writes (NVS) never broke it. Waiting for "USB idle"
  is no answer: PipeWire's loopback keeps the device open for good.
- **Buffer DMA + PTI** (`CFG_TUD_DWC2_DMA_ENABLE`, `CFG_TUD_DWC2_PTI_ENABLE`,
  `CFG_TUSB_MEM_ALIGN` 64). In slave mode the ISR moved every word by hand and
  a late re-arm lost packets in pairs (23-frame slips).
- With DMA the audio class's OUT handler must re-arm even after a zero-length
  or failed packet (patched: no `TU_VERIFY` before the re-arm).
- **Re-arm the OUT endpoint before processing the packet**, into a second
  buffer (patched in `audiod_rx_xfer_isr`). Processing first left the endpoint
  unarmed when the next packet came 125 us later; that packet was lost and the
  endpoint then stayed silent for **2–8 ms** until the controller reported the
  failed transfer. Seen every ~4 s as soon as the hook did real work.
- **The fast clock's (PTP, esp_timer) pair must be read with interrupts
  masked.** It was read open and discarded when anything got in between. The
  USB interrupt (host clock, every 125 us) and the publish (our clock, every
  250 us) drift past each other at tens of ppm, so when they met they stayed
  together for dozens of readings in a row; all were discarded, the clock was
  declared invalid after 5 ms, and the hooks dropped every packet for 1–15 ms —
  every ~4 s, **the beat period of the two clocks**, and only on some boots.
  It looked exactly like a deaf USB endpoint (armed, enabled, nothing
  arriving) and cost hours chasing the controller: parity re-alignment, lost
  feedback packets, flash writes, bus contention were all wrong. The tell that
  was missed: the hook's own early-return path did not update the diagnostic
  timestamp, so "no packets" really meant "packets I threw away". **When a
  counter says nothing arrived, check every exit of the code that counts.**
  Also: validity timeout is now 100 ms, not 5.
- A periodic fault with a period of seconds that moves from boot to boot:
  compute the beat between the two clocks involved (125 us / ppm) before
  looking for a timer with that period.
- The fast clock must ignore a single wild reading: the EMAC's seconds and
  sub-seconds are read separately and a read across the second boundary is
  exactly one second off (seen: a jump of 96000 frames). Believed only after 8
  consecutive readings. `mclk_now_samples()` has the same weakness.
- The stock path, kept as fallback knowledge: **FIFO_COUNT feedback has zero
  gain for thresholds above 8192 bytes** (`65536 / threshold_bytes / 8` in
  integers). At half of a 640-frame FIFO the host was never steered: the level
  wandered 0..640 and ran dry once a minute.
- TinyUSB FIFO depth must be **< 32768 bytes** (16-bit indices): a larger FIFO
  accepts nothing and the host reads I/O errors.
- IN flow control needs the sample rate, which TinyUSB only learns from a
  SET CUR; Linux skips that for a single-rate clock →
  `tud_audio_n_set_tx_sample_rate()` (patch), called from the set-interface callback.
  The IN threshold is reset to half at every set-interface; set it again there.
- Both TinyUSB FIFOs are "overwritable": overruns are silent, the counters
  cannot see them.
- 16 ch × 32 bit × 96 kHz = 768 bytes per microframe, max packet 832
  (13 frames). bcdDevice 2 since the switch to 32 bit (hosts cache descriptors
  per version).
  One USB rate per boot = the network rate.

### Transmit flows: unicast modes and multicast (2026-12-03)
- **A receiver picks the packet size, we only offer a maximum** (`fpp=<max>,2`
  in the channel records). The Prodigy takes the maximum: fpp 16 in the
  0.5 ms mode, fpp 48 as soon as the device latency is 1 ms. Packets per
  second, not channels, are what core 1 pays for, hence the two modes and
  the packet-rate budget; a request over either limit is refused with
  "too many flows" (0x0315), which is what the protocol has for it.
- 1 ms mode measured with `tools/tx16.py` (the PC as 12 one-channel
  receivers, fpp 48) on top of 3 Prodigy flows: 34 700 packets/s, 0 irregular
  timestamp steps, aoip_tx 59 % with USB idle, wake gap <= 289 us. Not yet
  measured: 16 real receivers, and that load with USB streaming.
- **Multicast flows** are created by the controller (ARC 0x2201, deleted with
  0x2202, listed in 0x2200 -- layouts from inferno `arc_server.rs`), kept in
  NVS (`txmc`), advertised as `_netaudio-bund` records `<id>@<device>` with
  `a.0`/`p.0`, and each channel in one carries `b.<id>=<slot>` in its
  `_netaudio-chan` TXT. `tools/mcast.py` does what the controller does.
  Verified: 6000 packets/s per flow at the PC, record contents, and a
  bit-exact 90 s loop with the Prodigy receiving from the groups.
- The Prodigy does not move everything: after our reboot it took 12 channels
  from the groups and kept one unicast flow (channels 9-12) that it had asked
  for in the first second. Its choice; audio is right either way. Not known
  whether Dante Controller shows or accepts these flows -- never tried.
- **mDNS host name fixed per board, the same under AoIP and AVB** (1.1.0, 2026-12-05):
  `n-series-usb16-xxxxxx.local` / `n-series-dac8-xxxxxx.local` (the MAC's last
  three bytes); it does not follow a rename. In the AoIP firmwares the device
  name is the services' instance name (what Dante Controller shows) -- a
  Prodigy's host is `DANTE-IO-xxxxxx.local` too -- and `_http` is advertised.
  `aoip_mdns_hostname()` still returns the DEVICE name (ARC, flow requests);
  `aoip_mdns_host()` the mDNS host. Tested with ARC 0x1002 (dantectl's
  proto.py) and avahi's `_netaudio-arc` under the new host; Dante Controller
  on macOS works with it through the USB adapter (user, 2026-12-09).
- **Device name and rename (1.2.5 / DAC8 1.2.3, 2026-12-11).** Default
  `N-Series-USB16-xxxxxx` (MAC's last three bytes), kept in NVS `dev/name`
  when renamed. **Letters, digits and `-` only**: Dante Controller's Rename
  Device field (`DeviceNameDocument` in `DanteController.jar`) silently
  refuses any other character and stays EMPTY -- that was the `_` in
  `N-Series_USB16`. Rename = ARC `0x1001`, content the new name
  NUL-terminated; answered OK, applied after the reply (`s_new_name`).
  mDNS announces services newest first in ONE packet of at most 32 answers:
  `_netaudio-arc` / `_netaudio-cmc` are therefore added LAST, or after a
  rename Controller saw only the goodbye and found the new name only on a
  re-search. ARC `0x3320` is answered 0x31 (as a Prodigy): with 0x22 DC
  re-polled 0x1100/0x3320 every 3 s.
- **ARC `0x2002` is left unanswered (0x22) on purpose** (user, 2026-12-11).
  An extended TX channel list: DC sent it ~90 times in one session to the
  new board (content `0001 0001 0010`), trigger unknown -- not the rename.
  A Prodigy answers: u16 record size 0x14, u16 offset of a 24-byte shared
  block (holds its latency, 500000 ns, and unknown 0x1167 / 0x0140 / 8 / 2),
  u8 0x20, u8 count, u16 record offsets; per channel `0a00, ch, name off,
  0000, 0064, format off (same block as 0x2000), 0000, 7fff, ch, 0000`.
  The Switchover answers 0x22 too and DC works. Do not invent the unknown
  fields.
- **IP address from Dante Controller (1.2.6 / DAC8 1.2.4, 2026-12-11)**,
  `netcfg.c` (same file in both trees). Network Config unlocks with bit
  0x40 in `c[0x16]` of the 0x60 versions message (`hasStaticIp()`). 0x11
  is the full layout (one interface, flags 1 link up / 2 static, then the
  0x18-byte reboot record: filled = "must be rebooted"); 0x13 with a body
  (first byte = record count; DC's QUERY carries 8 zero bytes) is the write,
  repeated every ~2 s until 0x11 shows it, so NVS (`net/cfg`) is written only
  on a change. Static or dynamic (DHCP, link-local fallback), applied at the
  next boot: `esp_netif_dhcpc_stop` + `set_ip_info` before Ethernet starts.
  DC's Reboot = info 0x90, content u16 1. Tested by the user on USB16 and
  DAC8: static 169.254.3.30 after Reboot, back to dynamic. A static boot
  has its address after ~3 s (link-local ~13 s). Recovery: console `N`.
  The Mac reaches everything through this board's USB adapter with a
  link-local address: a static address outside 169.254/16 cuts it off.
- **Update mDNS records in place** (`mdns_service_txt_set_for_host`), never
  remove-all-and-publish: after such a burst a Prodigy and avahi both kept
  the old TXT of some channels although the board answered a direct query
  correctly.
- The group address is derived from our MAC and the flow id; real devices
  pick at random and check mDNS for a clash. We do not check.
- Multicast reaches every port of a switch without IGMP snooping, 4.6 Mbit/s
  per flow at 96 kHz.

### Protocol
- `mdns_query` for a channel must run its full 3 s with max_results 4. With 1
  it returns before the address is in; at 700 ms before the TXT is (rate reads
  as 48000). `chan_resolve` rejects answers without id/rate.
- One flow carries at most 8 channels; 16 channels from one transmitter = 2
  flows (`subscriber.c` was one flow per device).
- The send lead must stay below `TX_DELAY` minus the pump's run time, or every
  packet is silence with healthy-looking counters.
- The TX ring index must follow the PTP clock, not the count of frames written.
- **Encoding set (PCM 24 / 32)**, captured 2026-12-09 from Dante Controller
  (macOS, via the USB adapter) switching `01-Prodigy1-32` 24 -> 32 -> 24
  (`~/Desktop/encoding.pcap` on the Mac). Same scheme as the rate set:
  - Request, unicast to the device's 8700: info opcode `07 2a 00 83 00 00 00 64`,
    content `u32 1` (set), `u32 bits` (0x20 = 32, 0x18 = 24). Without content
    0x83 is the query we already answer.
  - The Prodigy does **not** restart. It multicasts to 224.0.0.231:8702, in
    this order: `0x0086` (`00000000 08000100 f97d3500`, meaning unknown),
    `0x0100` (`00010000 00000000`), `0x0080` rate table (unchanged), `0x0082`
    encoding table, `0x0100` again (`01010000 00200020` -- the same bytes
    after the switch back to 24), `0x0106` and `0x0120` (both empty).
  - `0x0082` table: `u16 0x18 (item size), u16 3 (count), u32 current,
    u32 0, u16 2, u16 0`, then the supported encodings `u32 24, 16, 32`.
  - ARC: DC re-reads everything afterwards. Only `0x2400` (TX channels) and
    `0x3400` (RX channels) change: in the shared format block
    `u32 rate, u8 1, u8 1, u16 0x18, u16 0x400, u16 enc, u16 enc, u16 0xe`
    the two `enc` fields go 0x18 -> 0x20; the first 0x18 stays. That is our
    `put_common_descriptor()`; the Prodigy answers 0x2400/0x3400 where we
    answer 0x2000/0x3000.
  - mDNS `_netaudio-chan` TXT on the Prodigy: `en` = current (24 / 32),
    `enc` stays 24, `pcm` = `3 e` / `4 e` (bytes per sample, then 0xe =
    the descriptor's pcm type). We now advertise the same (it was `pcm=3 4`);
    `chan_resolve` reads `en` first. Bundle records: only `enc`, set to the
    current encoding -- not checked against a real device.
- **Our implementation (2026-12-09, 1.2.1). PCM 32 verified end to end:** both
  USB16 and the DAC8 (1.2.0) switched to PCM 32 from Dante Controller,
  restarted, and the DAC8's flow from USB16 came back (request accepted, so
  32 bit; 6100 packets/s, 0 errors, 0 silent; DAC8 late 0 and no new underrun
  frames); mDNS `en=32 pcm=4 e enc=24`; heap 66 KB. No bit-exact loop test at
  PCM 32 yet (needs the Prodigy at PCM 32 and a Linux host). the
  set is stored in NVS (`rate/enc`) and the device restarts like on a rate
  switch (`announce_and_restart()` in `aoip_info.c`); the Prodigy switches
  live, we chose the restart because ring layouts and flow sizes are set up
  at boot. USB is S32_LE in both encodings. RX ring S32_LE; PCM 24 decodes
  word-wise as before (now any first channel, still 4n slots), PCM 32 one
  load per sample for any run of consecutive channels
  (`jb_write_be32_words`); both checked on the Mac against a byte reference
  with random data (2.7 M samples, 0 mismatches). TX ring in wire order,
  `s_bps` bytes per sample. Flow requests must match the current encoding
  (`bits != rate_enc_bits()` -> refused) and fit 1500-byte IP
  (`TX_PAYLOAD_MAX`): at PCM 32 the 1 ms mode offers fpp 1/3000 s, not
  1/2000 s (8 ch x 48 x 4 = 1536 bytes would not fit).

### Method
- Measure before theorising; most wrong turns here were plausible guesses.
  When a counter says 0 but audio is wrong, check what the counter can see.
- A test that overloads the board (extra flows) invalidates itself.
- When something is "cured" by a change, re-check the earlier "failed"
  experiments made while the real fault was still present.

---

## Open work
0. (Solved 2026-12-02: the rare hold-off was a missed reschedule after
   priority inheritance, see "Tasks, cores, priorities". Two more faults fell
   out of the hunt: the esp_timer that lost an alarm, and the PTP time read
   across a second boundary -- "Ethernet" below.)
1. Ethernet CPU, what is left (the agent's rows 4-5): decode from the cached
   address with one cache invalidate per batch, a contiguous transmit arena
   with one writeback per batch. Estimated 3 us per frame each way; needs
   `esp_cache_msync` timed for 64 / 1536 / 9600 bytes first.
2. Measure true round-trip latency with one clock (a single duplex ALSA
   client, or `jack_iodelay`); the figures above are derived, not measured.
3. (Done 2026-12-03: receive default is 0.5 ms.) The Prodigy sees our packets
   up to 0.43 ms after their timestamp against its 0.5 ms: the thinner margin
   is now on the transmit side.
4. Soaks of hours; other hosts (macOS: audio works out of the box, user
   2026-12-09, no loop test or latency figures yet; Windows — shared mode stops at 8
   channels); 48 kHz re-test; the v3 chip build.
5. Needs the user: (Done 2026-12-09: Dante Controller on macOS shows all 16
   TX channels.) Still open: its view of
   the transmit meters in heartbeat 0x8002, and whether its "Create multicast
   flow" dialog works against this device (so far only `tools/mcast.py`).
7. **PCM 32 / 32-bit USB on the board.** Done 2026-12-09 with 1.2.1 (web
   update, confirmed): free internal heap 61.8 KB (1.1.0: 90 KB); macOS
   re-enumerated (bcdDevice 0.02) as 16 in / 16 out at 96 kHz and streams;
   mDNS `en=24 enc=24 pcm=3 e`. 1.2.0 aborted at boot (64 KiB TX ring did not
   fit) and rolled back to 1.1.0 by itself. Still open: switching 24 <-> 32 from
   Dante Controller, loop tests in both encodings (`looptest.py` bits 24 /
   32) through the Prodigy at the same encoding, and the Prodigy's view
   (`prodigy_hb.py`). Then: a live switch without restart, like the Prodigy.
8. (Solved 2026-12-09, 1.2.4: patching while streaming is inaudible -- see
   "Flash writes stop the chip". Left: a flash stall can make the playback
   hook count buffered packets as lost (`lost` +42 once, level +11 for a
   moment, nothing audible); the DVS flow still loses packets at 0.5 ms.)
6. Small: the `p4v3` defaults untested here; `media_clock.c` still carries the
   DAC8's `dma_depth` plumbing (always 0).

## Related trees
- `../esp32p4-aoip-rx` — the DAC8 this came from; its README has the measured
  history of PTP, latency and the EMAC hang.
- `../FPGA/dante-usb` — the user's FPGA version (LiteX/LiteEth + LUNA):
  reference for the transmit control plane (`firmware/dante_tx.c`,
  `dante_flows.c`), the feedback servo and `docs/LATENCY.md`. Gateware ideas
  transfer; gateware does not.
- `../esp32p4-usb16-spike` — the first feasibility test (16x16 UAC2 loopback,
  raw EMAC transmit timing). Superseded.
- `../TerminalDanteControl` — read-only controller, used here for subscriptions.
- `../inferno` — protocol reference (specification only; no code copied).
