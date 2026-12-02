# USB16 — 16x16 USB Audio (UAC2) <-> AoIP bridge on an ESP32-P4

A Waveshare ESP32-P4-ETH that shows up on a computer as a 16-in / 16-out USB
sound card and on the network as a Dante-compatible ("AoIP") device with 16
transmit and 16 receive channels. 24 bit, **96 kHz is the target** (48 kHz also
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
| `looptest.py <secs> hw:3,0 <dir>` | plays a random 24-bit signal on all 16 channels and records all 16 (writes `play.raw`, `rec.raw`) |
| `loopan.py <dir> <secs> [chans]` | compares them in 5 s blocks (constant memory): dropout events, bad samples, **slips** (time, frames). Its dropout lengths are quantised to 32 samples — do not read meaning into 32/64/96 |
| `prodigy_hb.py <ip> <secs>` | listens to a device's heartbeat (224.0.0.233:8708): **its** measured latency per flow (0x8003, samples) and missed packets (0x8004). The only trustworthy view of how our transmit looks to a receiver |
| `txtest.py` | the PC acts as a receiver: requests flows on 4455, checks timestamps and a counter pattern bit-exactly. Tests USB→network without the Prodigy. A 5th flow overloads core 1 — do not run it on top of the Prodigy flows and trust the result |
| `txlead.py T<us>` / any byte | UDP 7779: set the send lead / dump all counters |
| `capcheck.py` | levels and zero runs of a raw 16-channel capture |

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
  the ring slot of their timestamp, stored as the USB side wants them (S24_3LE).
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
| Latency we advertise on our TX channels | 0.5 ms (a receiver plays at max(own, this)) | `aoip_tx_latency_ns()` |
| Send lead | 24 frames = 0.25 ms, max 0.3 ms | `s_lead_frames` |
| Receive latency default | 0.75 ms (min 0.5 ms; NVS overrides) | `AP_LATENCY_US_DEFAULT`, `rate.c` |
| Receive ring / TX ring | 2048 / 1024 frames | `AP_RING_FRAMES`, `TXR_FRAMES` |
| EMAC descriptors | 48 RX, 20 TX, 1600-byte buffers | `sdkconfig.defaults` |
| RX interrupt watchdog | 44 (~62 us) | `eth_ts.c` |

Device-added latency now: about **0.6 ms** USB→network (TX_DELAY), and one to
two USB microframes (**0.13–0.25 ms**) on top of the receive latency setting
(0.75 ms) network→USB. The Prodigy (own setting 0.5 ms) runs our flows at
0.5 ms. Derived from the design and the regulated level, not yet measured
with one clock.

### Measured state (2026-12-02, through the Prodigy, 16x16 @ 96 kHz)
- **Settings: advertise 0.5 ms, receive 0.75 ms.** 5-minute loop: all 16
  channels bit-exact, 0 bad samples of 460.8 million, 0 slips; the Prodigy
  sees our packets at most 0.34 ms after their timestamp, 0 missed; we miss 0
  of its packets.
- Receive margin (status line "tightest margin": frames a packet is ahead of
  the read position; 72 = the whole 0.75 ms): never below 42 in 20 minutes.
  At 0.5 ms receive (48 frames) it was never below 19 in 10 minutes, with 0
  late and 0 missed on the board's counters -- but that run's bit comparison
  was lost (the analysis job was stopped for memory), so 0.75 ms stays the
  default until a 0.5 ms run has been compared.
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

### USB (TinyUSB, DWC2)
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
- 16 ch × 24 bit × 96 kHz = 576 bytes per microframe, max packet 624.
  One USB rate per boot = the network rate.

### Protocol
- `mdns_query` for a channel must run its full 3 s with max_results 4. With 1
  it returns before the address is in; at 700 ms before the TXT is (rate reads
  as 48000). `chan_resolve` rejects answers without id/rate.
- One flow carries at most 8 channels; 16 channels from one transmitter = 2
  flows (`subscriber.c` was one flow per device).
- The send lead must stay below `TX_DELAY` minus the pump's run time, or every
  packet is silence with healthy-looking counters.
- The TX ring index must follow the PTP clock, not the count of frames written.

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
3. Receive latency 0.5 ms as the default: looks clean on the counters (see
   "Measured state"); needs one bit-compared run. Mind the PC's memory: a
   10-minute `looptest.py` holds the whole signal in RAM.
4. Soaks of hours; other hosts (macOS, Windows — shared mode stops at 8
   channels); 48 kHz re-test; the v3 chip build.
5. Needs the user: Dante Controller's view of the 16 TX channels (ARC
   0x2000/0x2010 were ported from the FPGA and never checked against it) and
   of the transmit meters added to heartbeat 0x8002 on 2026-12-02.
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
