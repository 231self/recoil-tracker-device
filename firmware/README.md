# recoil-tracker — firmware

Tracker firmware for the **Nano 33 BLE Sense Rev2** (nRF52840 + BMI270 IMU):
continuous 1.6 kHz motion capture, segmentation into contract records, and
BLE streaming of the **tracker sync contract** (`protocol/`, contractVersion
**1**).

> **The normative GATT surface is
> [`protocol/gatt-binding.md`](../protocol/gatt-binding.md)** (owned by this
> repo, mirrored by the apps' `BleDefinitions`). The UUIDs below are
> repeated prominently for convenience; the binding file wins on any
> disagreement.

## GATT UUIDs (contract v1 — scheme `54524bXX-0001-4000-8000-54524b53594e`)

**Service — `54524b00-0001-4000-8000-54524b53594e`** (local name
`RecoilTracker`)

| # | Characteristic | UUID | Properties | Payload |
|---|----------------|------|------------|---------|
| 01 | identity | `54524b01-0001-4000-8000-54524b53594e` | READ | `{"deviceId":"…","model":"Nano 33 BLE Sense Rev2","firmware":"0.2.0-dev","algorithmVersion":1,"fifoOverflows":N,"discardedChunks":N,"txStalls":N}` |
| 02 | session | `54524b02-0001-4000-8000-54524b53594e` | READ (never written by the app) | `{"sessionId":"s-…"}` |
| 03 | record-summary | `54524b03-0001-4000-8000-54524b53594e` | READ | ASCII `"<recordCount>:<contentHash>"` — the device's claimed session totals |
| 04 | record-data | `54524b04-0001-4000-8000-54524b53594e` | NOTIFY | fragmented `SyncChunk` JSON (below) |
| 05 | control | `54524b05-0001-4000-8000-54524b53594e` | WRITE | `SyncAck` JSON or `{"command":"resume","fromIndex":N}` |

A contract bump changes the time-mid (second UUID group) and **invalidates
discovery** — see `protocol/gatt-binding.md`.

### Control payloads (written by the app)

```jsonc
{"sessionId":"s-…","chunkIndex":0,"recordCount":1,"contentHash":"…","accepted":true}  // SyncAck
{"command":"resume","fromIndex":0}   // re-send starting from chunk index 0
```

`accepted:true` removes the oldest queued chunk and starts the next queued
chunk immediately; `accepted:false` (rejected chunk) re-sends the queue
head so it stays resumable. The queue is bounded (5 serialized-chunk slots
of 16 KiB): when full, a new segment is dropped before entering the
record-summary claim (counted as `segDropped` and in identity's
`discardedChunks`, never overwriting an unacked chunk), and the queue
head stays offered to the pump so it drains as soon as a subscribed
central is available. The app re-reads identity on stop and flags any
increase in `discardedChunks` or `fifoOverflows` as data loss.
The firmware accepts `{"command":"session-start"}` /
`{"command":"session-stop"}` as the binding's app-written **session
control commands** (`protocol/gatt-binding.md`): the app starts a new
session before capture and stops it before waiting for the terminal
marker and reconciling record-summary. Boot still starts a session for
bench use without a central.

### Record-data transport framing (GATT layer, not part of the contract JSON)

One `SyncChunk` is notified as **fragments**: the **first fragment** is the
ASCII header `#<chunkIndex>|<totalLen>|` immediately followed by the first
payload bytes; **subsequent fragments** are raw continuation bytes. The
consumer reassembles `totalLen` bytes, parses the JSON, and acks via
control. Fragments are up to the negotiated ATT payload (`MTU − 3`, up to
244 bytes; 20 bytes at the default MTU). The first fragment always begins
with the header; continuation fragments carry raw payload bytes. The
**terminal transfer marker** is a chunk with `totalLen` 0
(`#<chunkIndex>|0|`), sent when the session stops **after every queued
chunk has been transmitted and acked** (no terminal for an empty queue). The JSON never contains a leading `#` outside strings and
generated ids are `[A-Za-z0-9_-]`, so a notification starting with `#` is
unambiguously a header.

Sends are **queued unconditionally and paced asynchronously**
(`queueChunk` + `pumpTx` over the pure `tx_pump.*` state machine): a chunk
built while **no central is present is still queued**, and transmission
starts by itself once a central connects and subscribes to record-data —
gating the queue on connection was a real bug (the sender stayed dead for
chunks built offline). At most one fragment goes out per loop pass after an
adaptive interval (starts at 30 ms, backs off when a send blocks in the
BLE stack, speeds up to a 5 ms floor when sends are fast), and the send
offset is retained across passes and reconnects — no resume command is
needed to start or continue a transfer (resume stays for re-sending from
an index). Blocked/failed sends are counted in identity's `txStalls`; the
heartbeat prints `tx=<state>/<fragmentsSent>/<bytesSent>` with state one
of `idle|queued|blocked|waiting-cccd|sending|sent|err` plus `txAttempts`,
so the pump's readiness reason is readable from a single heartbeat line.

### Record-summary semantics

`recordCount` counts every `SegmentRecord` produced in the session
(claimed whether or not delivery succeeded); `contentHash` is the SHA-256
over the canonical JSON of the session's **full** segments array — the same
encoding as a chunk's hash preimage, accumulated across the session. The
app reconciles finalize against this claim and surfaces any mismatch as a
recovery problem (sync-contract "Finalize reconciliation").

## Build

```sh
export JAVA_HOME=/opt/homebrew/opt/openjdk@17   # macOS Homebrew OpenJDK 17
arduino-cli core install arduino:mbed_nano      # once
arduino-cli lib install ArduinoBLE              # once (2.1.1)
arduino-cli lib install Arduino_BMI270_BMM150   # once (1.2.4)

arduino-cli compile --fqbn arduino:mbed_nano:nano33ble firmware/recoil-tracker
```

Flash (needs a Micro-B **USB data** cable — deferred until a board is
available): `arduino-cli upload --fqbn arduino:mbed_nano:nano33ble
firmware/recoil-tracker`, or open the sketch in Arduino IDE 2 and upload to
*Arduino Nano 33 BLE*. Serial monitor at 115200 baud shows the boot
self-check (`SELF_CHECK_OK empty-list 4f53cda1…`), session events, and a
5-second heartbeat. The **drain probe runs only AFTER the first
heartbeat** (round-5 hardening) and prints its phase lines —
`PROBE start` → `PROBE hooks tmr=… apsrslt=… aps=…` →
`PROBE i2cmap bind=Wire1 sda=… scl=… sdn=0x… scln=0x… active=…` →
`PROBE i2cmap0 pscl=0x… psda=0x… en=… fr=0x…` →
`PROBE i2cmap1 pscl=0x… psda=0x… en=… fr=0x…` →
`PROBE twim=… id=…` → `PROBE twimdbg en=… ev0=… evsw=… pscl=…
psda=… addr=… rmax=… shts=… evA=… amtA=… toA=… tamt=… errsrc=…
evA2=… tamt2=… slow=… evB=… amtB=… toB=… mode=…` →
`PROBE wait pinseen=… why=…` → `PROBE regs` →
`SELF_CHECK_OK|FAIL drain-batch-us=… keepup=… tries=… samples=…
aps=… read=… ext=… tdata=… tcfg=… tdelay=… tint=… tlen=… us96=…
pfix=… pfall=…
pinseen=… pinlvl=… why=…
wmreg=… mapreg=… ioreg=… twi=…` — **one gate, one verdict** (round 7):
OK/FAIL tracks only whether a fast load ever succeeded — exactly what
`pin=` reports — while `keepup=ok|slow` is the advisory speed verdict
(best load vs 9000 µs, a 10 % margin under the 10 ms arrival period).
`drain-batch-us` is the fastest of up to `samples=3` probe loads;
`read`/`ext` split it into I2C-read vs extract phases and
`tdata`/`tcfg`/`tdelay` name the two I2C transactions + the driver's
APS delay inside that read (they sum to `read`); `tint`/`tlen` time the
fallback gate's small reads as a fixed-cost baseline; `aps` is a raw
1-byte PWR_CONF.ADV_POWER_SAVE read — TRUE hardware bit0 (0/1,
255 = unreadable; the bmi2_*_adv_power_save calls are out of the
runtime path since round 9) with `apsrslt` = 0 ok / 1 read failed;
`pfix=on|off` says the TWIM EasyDMA burst path passed its chip-id
validation and `pfall=` counts burst attempts that fell back to stock;
`us96` is a timed 96-byte twin read — so the
last line seen always
pinpoints the step a probe fault would have hit, and heartbeat #1 is
printed no matter what the probe does. Throughput is visible directly: `rate=` is the number
of samples drained since the previous heartbeat — **~8000 at the 1600 Hz
capture rate** (a flat `rate` far below that means the drain path is
starving; the old `drained` field was a per-loop-pass count and could not
prove throughput). Sender health is equally direct: `tx=<state>/<fragments
sent>/<bytes sent>` (state = `idle|queued|blocked|waiting-cccd|sending|
sent|err` — `blocked` means no central, `waiting-cccd` means subscribed
notify is missing) plus `txAttempts` and `txStalls`. The heartbeat also
prints ring fill, drops, saturation, segments, the last segment's onset
trigger as `trigger=<axis|yaw|pitch|none>` (`axis` = any accelerometer-axis
onset — rearward/lateral/vertical; `yaw`/`pitch` = rate onsets; `none` = no
segment yet this session), chunk state,
`fifoOverflows`, `nonFinite`, `discardedChunks`, and the drain-path
probes `drain=<fast>/<fb>/<fail>` (which path loaded batches since the
last heartbeat), `batchUs=<read>/<ext>` (phase split of the last fast
load: `<read>` = `bmi2_read_fifo_data`'s I2C read + 2-byte config read
+ 450 µs APS delay, `<ext>` = the two extractors + pairing — **there
is no arrival wait anywhere in the load**; shape legend: `<ext>` ≲100
µs = pure CPU, `<read>` ≈4400 µs = 194 byte-times at 400 kHz wire,
`<read>` ≈10400 µs = the round-6 value under investigation — the
probe's `us96=` 96-byte twin splits per-byte transport cost (≈half)
from a fixed per-read stall (≈same)), `pass=<n>` (loop passes since the
last heartbeat → avg pass
period = 5000/pass ms), `pin=<ok|fail>` (the INT1 level gate — reads
`fail` until the post-heartbeat probe has run, `ok` after it passes),
`wmfire=<n>` (watermark interrupt **rising-edge** assertions since the
last heartbeat — **reads 0 while a permanent FIFO backlog holds INT1
high**; returns ≈100/s once the drain keeps up), and `wmedge=<n>`
(GPIO INT1 level transitions counted in poll() itself — 0 = the pin
never changed level, ≈2 per drain batch once the FIFO dips below the
watermark between drains).

## Capture

- **Rate:** BMI270 accelerometer **and** gyroscope ODR **1600 Hz** (the
  highest paired rate both channels support — the spec's 1.6 kHz), FIFO
  watermark interrupt (8-sample batch) on INT1; the loop drains the FIFO into
  a 512-sample ring buffer (320 ms). The stock Arduino_BMI270_BMM150 driver
  runs at 100 Hz, so the sketch subclasses it with a 1600 Hz config.
  Sensor init and interrupt arming run once per boot (the mbed interrupt
  thread cannot be restarted); session restarts only reset session state.
- **Drain (bulk path — gap report P0-3 fix, twelve rounds):**
  `ImuCapture::poll()` **empties the FIFO completely on every call** —
  repeated drain batches within one pass, bounded by
  `kMaxBatchesPerPass` (32 × 16 pairs = one ring's worth) so a single
  pass can never overrun the ring (the consumer pops the whole ring
  right after `poll()`).
  1. **Round 1 (280/s → 819/s):** one 8-sample batch per loop pass made
     throughput follow loop-pass latency (bench: `rate=` ≈ 1300–1500 per
     5 s = **280/s** = one batch per ~28.6 ms pass), and I2C sat at the
     100 kHz default. Fixed with the multi-batch bulk loop +
     `Wire1.setClock(400000)` **after** `imu.begin()` (the library
     `begin()` recreates the mbed I2C object).
  2. **Round 2 (819/s → 742/s):** replaced the library's 6-transaction
     `available()` gate with a watermark fast path: the stock
     `DRDY → INT1` mapping is dropped (FIFO capture never uses it) so
     INT1 is a **pure non-latched FWM level**, the watermark is raised
     to the drain batch (**16 pairs / 192 B**), and pin-high gates ONE
     register read (2 transactions). `available()` stays as the
     fallback when the pin gate fails boot verification (the stock
     96-byte watermark is restored then), and `push()` spaces stamps by
     the actual batch size. The bench read **3712 per 5 s = 742/s** —
     and the round-2 report's "100 kHz is eliminated by arithmetic"
     claim was **wrong** (it assumed the driver's 450 µs APS delays
     were active; the load times below say they are not).
  3. **Round 3 (root cause: the bus never left ~100 kHz):** byte-rate
     arithmetic on both post-fix rounds:
     - round-1 `available()` load: ~103 byte-times in 9.77 ms ≈ 95 kbit/s
     - round-2 fast load: ~195 byte-times in 21.5 ms ≈ 86 kbit/s
       (16 pairs per 21.55 ms = 742/s exactly)
     both ≈ **100 kHz nominal** → raw 11.1 kB/s → **926 pairs/s hard
     ceiling** (≤ 4630 per 5 s): `rate=` ≈ 8000 is *impossible* on a
     100 kHz bus; at 400 kHz the ceiling is ≈ 3700 pairs/s. The static
     `setClock` chain is verified correct end-to-end
     (`MbedI2C::setClock → mbed::I2C::frequency → i2c_frequency` maps
     400000 → K400 = `0x06680000`, matching `nrf52840_bitfields.h`
     "400 kbps (actual 410.256 kbps)", stored with a reconfigure flag
     that every `i2c_read`/`i2c_write` forces → `nrfx_twi_init` applies
     it). Round 4 then found the actual failure — it was **our own
     extractor check, not the bus** (see round 4).
     - **Boot line:** `SELF_CHECK_* drain-batch-us=<t> tries=<n>
       pinseen=<0|1> pinlvl=<0|1> why=<n> wmreg=<hex> mapreg=<hex>
       ioreg=<hex> twi=<twi0>/<twi1>` — the self-check **repairs** a
       slow bus (rebuilds Wire1 with `end()+begin()+setClock`, one
       attempt; every measured batch is delivered) and prints
       **register read-backs** taken before any watermark restore:
       `wmreg` = FIFO watermark (`0x00C0` = 192), `mapreg` = INT_MAP_DATA
       (FWM bit `0x02` for INT1; the stock DRDY bit `0x01` is
       deliberately unmapped), `ioreg` = INT1_IO_CTRL (`0x0A` =
       active-high + push-pull + output-enable), plus the nRF TWI
       FREQUENCY readback: `0x1980000` = 100 kHz, `0x06680000` = 400 kHz
       (TWI0 @0x40003000, TWI1 @0x40004000, FREQUENCY @+0x524 —
       `nrf52840.h`). `why`: 0=ok, 1=INT1 never high, 2=FIFO read
       failed, 3=extractor found no frames.
     - **Heartbeat fields** (existing fields untouched): `drain=<fast>/
       <fb>/<fail>` = which path loaded batches since the last
       heartbeat, `batchUs=<µs>` of the last successful load (read-shape
       legend below), `pass=<n>` loop passes since the last heartbeat
       (avg pass period = 5000/pass ms), `pin=<ok|fail>` (boot gate),
       `wmfire=<n>` = watermark interrupt assertions since the last
       heartbeat (hardware proof the FWM→INT1 mapping + pin + GPIOTE
       are live; ≈100/s ≈ 500 per 5 s in steady state).
  4. **Round 4 (pin=fail — the fast path was dead, and it was our
     fault):** the bench read `drain=0/928/0 … pin=fail` — 100 %
     fallback. Root cause: `loadWatermarkBatch()` rejected
     `BMI2_W_FIFO_EMPTY` — that is **1, a benign warning, not an error**
     — and `bmi2_extract_accel` returns it on *every* normal 192-byte
     headerless read, because the driver's boundary
     `(last_idx + 6) < fifo->length` rejects the frame that ends exactly
     at the declared length (186+6 == 192). The library ignores extract
     status entirely; our `!= BMI2_OK` check treated the normal
     completion as failure, so the boot probe never measured a batch →
     `pinGateOk_` stayed false forever. The bench arithmetic confirms
     the fallback-only shape: 3712 pops / 928 loads = **exactly 4.0
     pairs/load** = (7-pair full read — the same boundary drop — plus
     1-pair buffered `return 1` reads), `batchUs=4428` µs = full
     `available()` **at 400 kHz** (96 B + FIFO_CONFIG read + 4×450 µs
     APS delays), `698` µs = the int_status-only buffered read — i.e.
     **the bus was at 400 kHz all along**; round-3's "dynamic failure"
     guess was wrong. Fix: ignore extract warnings (validate counts like
     the library), declare `length = read + 6` after the I2C read so the
     final pair passes the boundary (the read itself stays a multiple of
     12 → tick alignment preserved; the 6-byte tail sits inside
     `fastData_`), take `min(n, ng)` instead of rejecting `ng != n`,
     zero-init `int_pin_cfg`, and add the `pinseen/pinlvl/why/wmreg/
     mapreg/ioreg` + `wmfire` probes above.
  **Expected after round 4 (steady state, no backlog): each cycle = the
  time to PRODUCE one drain batch — detection latency is absorbed by the
  FIFO accumulating during it, so the cycle is exactly 16 × 625 µs =
  10 ms regardless of loop speed (as long as detect+load < 10 ms, i.e.
  loop period ≲ 4.6 ms with the ~5.4 ms load) → `rate=` ≈ 8000 per 5 s,
  `fifoOverflows` ≈ 0, `drain=<N>/0/0`, `pin=ok`, `wmfire` ≈ 500 per
  5 s, `batchUs` ≈ 5000–5600, `pass` ≈ 2000+ — pending bench (not
  hardware-verified).**
  5. **Round 5 (round-4 flash crashed the board):** the round-4 image
     produced *zero* serial output and did not advertise — a fault/hang
     before the first heartbeat. A static bounds audit found **no**
     out-of-bounds in the new paths (the extract stride is decided by
     `frame = data_enable>>8 = 0xC0 = GYR_ACC_FRM` → both unpackers
     advance 12 bytes; `data_read_length = input × 12` bounds writes to
     16; the `+6` tail's max access is index 197 < the 198-byte
     `fastData_`), so the fix is structural + instrumented:
     - **`runDrainProbe()` moved out of `begin()`** and called by the
       sketch only **after the first heartbeat**: `setup()` always
       completes (advertising + heartbeat #1 can never be held
       hostage), the probe prints with the port already open, and any
       failure degrades to the proven `available()` fallback
       (`pin=fail`, ~742/s) instead of a dead board. The watermark
       stays at the stock 96 B until the probe runs — heartbeats #1
       therefore show `pin=fail` + `drain=0/N/0` by design; after a
       successful probe they flip to `pin=ok` + fast-dominated `drain`.
     - **Phase lines before every possibly-faulting step**
       (`PROBE start` / `PROBE wait` / `PROBE regs` / `SELF_CHECK…`):
       the last line visible on the next flash names the faulting step
       — hardware bisect without reflashing variants.
     - **Hard clamp** of the extracted pair count to
       `kDrainBatchPairs` (bounds by construction).
     - **New host suite `firmware/host-tests/fifo_boundary_test.cpp`**
       (wired into CI) runs the REAL Bosch `bmi2.c` extractor against a
       canary-guarded byte-exact replica of `fastData_`: pins
       `read % 12 == 0`, reproduces the old contract's
       `BMI2_W_FIFO_EMPTY` + `n = 15` (the round-4 regression), proves
       the `+6` tail yields 16/16 pairs with a matching gyro count,
       and proves **no OOB write** (canaries intact) under both
       contracts.
  **Expected after round 5: `SELF_CHECK_OK drain-batch-us=…` after
  heartbeat #1, then `pin=ok`, `drain=<N>/0/0`, `rate=` ≈ 8000 per 5 s,
  `fifoOverflows` ≈ 0 — pending bench (not hardware-verified).**
  6. **Round 6 (90 % of target — the arrival-wait theory was wrong):**
     the round-5 bench read `rate=7168/5s` (1434/s = 90 %),
     `drain=416/0/0` (100 % fast path), `pin=ok`,
     `fifoOverflows≈0.7/s`, `pass=13–14/5s`, `batchUs=10407–11313`,
     `dropped=16`, `wmfire=0`:
     - **No arrival wait exists.** `poll()` checks the INT1 GPIO level
       *before* starting the timer, and `loadWatermarkBatch()` is
       `bmi2_read_fifo_data` (one register read + a 2-byte config read
       + a 450 µs APS delay — source-verified, no loops or waits) plus
       pure-CPU extraction: `batchUs` was already the pure load. What
       blocked was the *pass*: `kMaxBatchesPerPass` was ring-sized (32),
       so a pass ran 32 back-to-back loads × 10.4 ms ≈ 333 ms and
       `loop()` executed once per ~370 ms — matching `pass=13–14/5s`
       (`5000/13.5`).
     - **The load time is the ceiling:** 16 pairs / 10.4 ms = 1538
       pairs/s < 1600 — while a load exceeds the 10 ms arrival period
       of 16 pairs, no scheduling can reach 8000/5 s. The FIFO then
       never drops below the watermark (permanent backlog → overflows
       ≈0.7/s × 200-sample events ≈ 140/s ≈ the 166/s shortfall ✓),
       which is also why `wmfire` reads 0.
     - **`wmfire=0`:** the library attaches `InterruptIn.rise()` —
       rising edges only. A permanent backlog holds INT1 HIGH forever,
       so no edges occur even though the level-gated drain keeps
       working; the count returns once the FIFO dips below the
       watermark between drains. The new `wmedge=` heartbeat field
       counts GPIO level transitions directly (independent of the IRQ
       path) to prove the same thing from the other side.
     - **`dropped=16`:** exactly one batch, once. `runDrainProbe()`
       delivers its measured batch *after* that pass's pop loop already
       emptied the ring, so the NEXT pass pushed its full 32-batch
       allowance (512) onto the 16-sample residue → 528 > 512 → 16
       pushes dropped the oldest 16 samples. Steady state never
       repeats it (every pass starts from an empty ring), hence
       `dropped` stable.
     - **Fixes:** `kMaxBatchesPerPass` 32 → 8 — a pass now blocks
       loop() ≤ ~87 ms (≤ ~40 ms at the wire-time target) instead of
       ~333 ms, and ring overrun becomes structurally impossible
       (8×16 = 128 + probe residue 16 = 144 ≪ 512; the pop loop
       empties the ring unconditionally after every pass). The cap
       never bought throughput: a load slower than the arrival period
       caps rate no matter how many batches stack up. `applyTwi1Clock()`
       now writes TWI1 FREQUENCY (K400) directly as well as
       `setClock()` — mbed caches the rate and nrfx applies it at init,
       so the probe's `twi=` readback proves which value is active.
     - **Instrumentation (one flash localizes the remaining ~5 ms):**
       `batchUs=<read>/<ext>` phase split (no arrival wait to time —
       the read phase IS the load), SELF_CHECK `read=`/`ext=` for the
       measured load, and `us96=` — a timed 96-byte twin read of the
       same shape (`≈half` of the 192-byte read ⇒ per-byte transport
       cost; `≈same` ⇒ a fixed per-read stall). Wire time at 400 kHz
       for 194 byte-times is ≈4.4 ms, so `read≈10400` with
       `us96≈half` points at the transport, with `us96≈read` at a
       per-read stall, and a `twi=` readback ≠ `06680000` at the
       clock (now hard-written).
  **Expected after round 6: `SELF_CHECK_… read≈… ext≈… us96=…`
  localizes the load overrun; if `read` lands ≈4.4–5.5 ms (or `twi=`
  showed a non-K400 clock, now written directly), each drain cycle
  becomes arrival-bound at 10 ms → `rate` ≈ 8000 per 5 s,
  `fifoOverflows` ≈ 0, `dropped` stable, `wmedge`/`wmfire` non-zero
  (≈2 per batch / ≈100 per s), `pass` high (passes return promptly) —
  pending bench (not hardware-verified).**
  7. **Round 7 (the load-time remainder gets a name):** — NOTE: this
     build flashed as `ee40a1f7` **crashed the board before the first
     serial line and before advertising**; its two pre-heartbeat hooks
     were the only delta vs the proven round-6 build, so round 8 moved
     them past heartbeat #1 (the round-7 analysis and instrumentation
     below are otherwise valid and retained). Bench data: `SELF_CHECK_FAIL drain-batch-us=10455 tries=1
     read=10298 ext=128 us96=3704 pinseen=1 pinlvl=1 why=0 wmreg=C0
     mapreg=2 ioreg=0 twi=6680000/6680000` and a later heartbeat
     `pin=ok drain=426/0/0 batchUs=10294/157 pass=53–55
     rate=6824→7040/5s` (1365–1408/s ≈ 88 %), `fifoOverflows≈0.8/s`:
     - **Proven on hardware:** `twi=06680000` = K400 active (round-6's
       direct register write landed); `pass=55/5s` (was 13) = the
       8-batch cap works; and `read=10298` vs the 10000 µs arrival
       period of 16 pairs is the ONLY remaining limiter — while a load
       ≥ 10 ms the ceiling is < 1600 pairs/s no matter what the
       scheduling does.
     - **(a) Advanced power save disabled at init:**
       `configure_sensor()`'s `bmi2_set_sensor_config` ends by
       re-enabling APS, so `bmi2_read_fifo_data` paid
       `dev->delay_us(450)` after every FIFO read — ~450 µs of the
       10.3 ms load. `ImuCapture::begin()` now calls
       `bmi2_set_adv_power_save(BMI2_DISABLE)` after the last config
       write; the probe reads PWR_CONF back as `aps=` (expected 0)
       and `tdelay=` shows the delay drop (before: the 450 µs inside
       `read=10298`; after: ~2 µs — **pending bench**, expected
       ≈ −450 µs on `drain-batch-us`).
     - **(b) Per-transaction timing:** `dev->read`/`dev->delay_us` are
       wrapped (chained to the library originals, installed once at
       init; four `micros()` calls per transaction) so the SELF_CHECK
       line names every µs inside the load: `tdata` (the 192 B
       FIFO_DATA transaction), `tdelay` (driver APS delay), `tcfg`
       (the 2 B FIFO_CONFIG read) — they sum to `read=` — plus
       `tint`/`tlen`, the fallback gate's `int_status`/`fifo_length`
       small reads as a fixed-cost baseline (the FAST path performs
       neither — it is exactly two transactions + one delay; round 7
       corrects the earlier 3-transaction model). The next bench's
       split names the remainder: `tdata` ≈ 9.8 ms ⇒ per-byte
       transport cost (→ polled TWIM-EasyDMA read); `tdata` ≈ 4.4 ms
       with a large `tcfg` ⇒ fixed per-transaction overhead (→ cache
       the config read, which never changes mid-session).
     - **(c) Deterministic verdict (the round-6 flap):** the probe
       collected one sample whose 10455 µs missed the budget →
       `SELF_CHECK_FAIL`, yet the same run opened the gate →
       `pin=ok` later: one gate, two verdicts. Now the probe collects
       up to `samples=3` successful loads and reports the FASTEST as
       `drain-batch-us` (contention only inflates a sample, so min =
       cleanest transport cost); the gate opens on the FIRST success
       (a slow load must never disable the fast path — it still beats
       the ~742/s fallback by ~2x); one bus repair, only while zero
       loads succeeded. `SELF_CHECK_OK|FAIL` tracks ONLY the gate —
       identically to `pin=` — and speed is the advisory
       `keepup=ok|slow` against `kBatchKeepUpUs = 9000` µs (10 % under
       the arrival period, leaving loop-overhead headroom). OK/FAIL
       and `pin=` can no longer disagree.
  **Expected after round 7: `aps=0` and `tdelay≈2` (the 450 µs APS
  wait is gone), `tdata`/`tcfg`/`tint`/`tlen` naming the remainder
  against wire-time expectations (192 B @400 kHz ≈ 4.4 ms), and one
  consistent verdict (`SELF_CHECK_OK` ⟺ `pin=ok`, `keepup=` the speed
  call). If the named load lands < 7 ms, a 16-pair cycle fits the
  10 ms arrival period with margin → `rate` ≈ 8000 per 5 s,
  `fifoOverflows` ≈ 0 at rest, `dropped` stable — pending bench (not
  hardware-verified).**
  8. **Round 8 (round-7 flash crashed the board — hooks moved past
     heartbeat #1):** `ee40a1f7` (host gates green) produced **zero
     serial lines, no advertising, USB enumerating** — dead between the
     boot prints and `bleService.begin()`, i.e. inside `startSession()`
     → `ImuCapture::begin()`. The round-7 pre-heartbeat delta was
     exactly two statements: `bmi2_set_adv_power_save(BMI2_DISABLE)`
     (the only new I2C transaction) and the transaction-timer pointer
     install (pure stores — statically incapable of faulting). Suspect
     audit: (a) recursion — impossible in the committed code (originals
     captured before overwrite, constant-init null, single install) and
     now structurally guarded (never capture our own wrapper; both
     wrappers bail before calling a null chain); (b) signature —
     `BMI2_INTF_RETURN_TYPE = int8_t` verified, compiler-enforced;
     (c) install-before-library-init — impossible: install ran after
     `imu.begin()` sets `bmi2.read` at its top; (d) interrupt context —
     wrappers only run where `dev->read` runs (loop context; the
     library's event thread only flips flags). The exact fault/hang
     instruction was not locatable statically (same as round 5), so the
     fix is structural:
     - **`begin()` reverted to the round-6 form byte-for-byte** (diff
       vs `45e6b8da`: no code change, comments only) — and
       `imu_capture.h` + the sketch are code-identical to round 6 too.
       Zero round-7/8 code now executes before heartbeat #1.
     - **Both hooks moved into `runDrainProbe()`**, which the sketch
       only calls on `heartbeatCount==1` — setup(), advertising, and
       heartbeat #1 can never be held hostage by instrumentation
       (round-5's guarantee now covers every round-7 hook).
     - **Defensive hooks:** an APS failure is ignored (the 450 µs
       driver delay stays and `tdelay=` names it); the wrapper install
       either fully succeeds or leaves the stock pointers untouched
       (`tmr=off`, timing fields read 0); both wrappers return before
       calling a null chain (read → `BMI2_E_COM_FAIL` → loads fail →
       proven fallback → degraded fields; delay → skipped).
     - **`PROBE hooks tmr=… apsrslt=… aps=…` phase line** prints
       AFTER the hooks: a fault inside them leaves `PROBE start` as
       the last line (that block is the only code between the two
       lines); a fault anywhere later leaves `PROBE hooks …` — one-line
       bisect without reflashing.
  **Expected after round 8: boot line + `BLE advertising as …` +
  heartbeat #1 visible unconditionally, then `PROBE hooks tmr=ok
  apsrslt=0 aps=0`, then `SELF_CHECK_… aps=0 tdelay≈2 tdata/tcfg/
  tint/tlen named …` — pending bench (not hardware-verified).**
  9. **Round 9 (aps calls removed at source + TWIM EasyDMA tdata fix):**
     Parent hardware bisect: round 6 (45e6b8da) booted, round 8
     (7f6f23f1) died, **round 8 with ONLY the two aps calls neutered
     booted (`PROBE hooks tmr=ok apsrslt=42 aps=43`)** —
     `installTransactionTimers` exonerated,
     `bmi2_set/get_adv_power_save` implicated. Living timing table
     from that build: `drain-batch-us=10537 keepup=slow tdata=9163
     tcfg=226 tdelay=939 tint=723 tlen=3821 us96=3827
     twi=6680000`.
     - **aps root cause (source-level):** audit of both functions —
       `null_ptr_check` touches only dev/read/write/delay_us (all set
       by the library), the BMI2_SET/GET_BIT_POS0 macros are
       integer-only, `get_regs`/`set_regs` are the exact shapes the
       probe's own read-backs and `bmi2_set_fifo_wm` use successfully,
       `dev->aps_status` is a valid zero-init global member,
       `dummy_byte`=0 (the `len+dummy_byte` read is 1 B into
       `temp_buf[128]`), `intf`/`intf_ptr` set — **no
       structurally-unsafe field; the dupm/prev_sel/intf-variant
       candidate does not exist in these functions.** Call-site map:
       ~30 sites, every one either an APS dance gated on
       `aps_status==BMI2_ENABLE` (the field is 0 — only
       sec_init/soft_reset/write_config_file set it, none called by the
       Arduino library) or a feature/NVM path never executed — **these
       two functions had NEVER run on this board before round 7; the
       two contexts tried (pre-heartbeat in begin(), post-heartbeat in
       the probe) both ran with the FIFO streaming — the one context
       the surviving boot code never exercises.** Their unique
       operation is a PWR_CONF (0x7C) read-modify-WRITE no other code
       performs here (runtime writes: FIFO_WTM=0x46, FIFO_CONFIG=0x48,
       INT1_IO_CTRL=0x53, INT_MAP_DATA=0x58, CMD=0x7E — none 0x7C);
       a register value cannot HardFault the MCU and the software
       paths are proven shapes — **the mechanism is not statically
       resolvable.** Resolution: **both functions are OUT of the
       runtime path entirely**; `aps=` now comes from
       `readApsHardware()` — a raw 1-byte PWR_CONF read (the one I2C
       op proven everywhere) — TRUE by construction (0/1/255),
       `apsrslt` reports its status. **No PWR_CONF write this round:**
       if bit0 reads 1, APS is documented-as-accepted (the allowed
       option) and `tdelay=` shows its cost; a disable attempt needs
       its own evidence-based round — the next hypothesis is the
       pre-streaming context (the surviving boot dance ran before
       `setContinuousMode`). The `dev->aps_status` driver field is
       left untouched so delay behavior cannot regress.
     - **tdata root cause + fix:** `tcfg=226 µs` for 2 B proves K400;
       `tdata=9163 µs` for 192 B vs wire ≈4.4 ms leaves ~4.8 ms of
       transport overhead that GROWS with length (96 B→3827 µs,
       192 B→9163 µs = 2.4× for 2× bytes → bigger batches cannot win;
       384 B would be worse). The stock path services the legacy-TWI
       byte loop through the mbed/nrfx machinery (per-byte event
       handling + waits that BLE radio windows can stall mid-transfer)
       — small reads (226 µs) rarely overlap a radio window, multi-ms
       reads almost always do. Fix: **TWIM EasyDMA burst read** —
       TWI1/TWIM1 share base 0x40004000 (ENABLE 5=TWI / 6=TWIM; PSEL
       + FREQUENCY are the same registers in both maps, so pins and
       K400 survive the switch), the payload moves in hardware with the
       CPU free (LASTTX_STARTRX + LASTRX_STOP shortcuts, one
       EVENTS_STOPPED at the end), NVIC IRQ4 disabled for the bounded
       transfer, timeout → TASKS_STOP → teardown on every path → stock
       fallback. Gated by a **chip-id validation** (`PROBE twim=on
       id=24`) before it ever sees FIFO data; payloads ≥64 B ride it
       after that (`pfix=on|off`, `pfall=` counts fallbacks).
       Target: tdata ≈4.4–5 ms → drain-batch ≈5.5–6.5 ms → sustained
       ≥1600/s with margin.
  **Expected after round 9: boot + heartbeat #1 unconditionally;
  `PROBE hooks tmr=ok apsrslt=0 aps=<0|1>` (TRUE hardware bit0 — if 1,
  APS is documented-as-accepted), `PROBE twim=on id=24`,
  `SELF_CHECK_… pfix=on pfall=0 tdata≈4500–5500 (was 9163)
  drain-batch-us≈5500–6500 keepup=ok` → `rate` ≈ 8000 per 5 s,
  `fifoOverflows` ≈ 0 at rest, `dropped` stable — pending bench (not
  hardware-verified).**
  10. **Round 10 (TWIM debug — id=0 named the broken link):** round-9
      bench on `85f763c0`: boot OK (aps removal holds), `PROBE hooks
      tmr=ok apsrslt=0 aps=1` (hardware PWR_CONF truth: APS enabled —
      documented-as-accepted ✓), **`PROBE twim=off id=0`** (chip-id
      validation read all-zeros → the gate refused → `pfix=off`, FIFO
      stayed on the stock path — degrade-not-die held everywhere),
      `tdata=8135 drain-batch-us=9549 keepup=slow pfall=0`, `pin=ok
      drain=411/0/0`, `rate=6400–6584/5s` (~1300/s, 81 %),
      `fifoOverflows≈0.7/s`.
      - **Register-map evidence (both struct views parsed from
        nrf52840.h):** ENABLE (0x500), PSEL.SCL/SDA (0x508/0x50C),
        FREQUENCY (0x524), ADDRESS (0x588), SHORTS (0x200) and the
        task/STOPPED/ERROR offsets are **identical** in `NRF_TWI_Type`
        and `NRF_TWIM_Type` — the mode switch cannot lose pins, clock
        or address (round-9's stock path kept working after teardown:
        `drain=411/0/0` proves it). Only RXD/TXD differ (byte regs vs
        EasyDMA PTR/MAXCNT/AMOUNT/LIST), which is why TXD/RXD are
        re-armed per phase.
      - **Defect 1 — event-clear order (hypothesis 1):** round 9
        cleared events at ENTRY and *then* wrote ENABLE=6. If the
        TWI→TWIM mode switch itself raises EVENTS_STOPPED, that event
        lands AFTER the clear and the wait loop completes instantly
        with RXD.AMOUNT=0 → `ok=false` → id=0. Fix: configure while
        DISABLED (ENABLE=0 → ADDRESS/SHORTS/TXD/RXD), switch to 6,
        **read ENABLE back (`en=`)**, snapshot **`evsw=`** (events
        raised by the switch itself), then clear ALL events
        immediately before TASKS_STARTTX.
      - **Defect 2 — protocol shape (hypothesis 3):** the stock read
        (`bmi2_i2c_read`) is START+regaddr+**STOP**+START+read+STOP
        (`endTransmission(true)` then `requestFrom`); round 9 assumed
        a repeated start (SHORTS LASTTX_STARTRX) — the standard
        figure, but never proven on this board. Fix: **shape A** =
        repeated start; on any failure **shape B** = the stock
        stop-between sequence (LASTTX_STOP → STARTRX → LASTRX_STOP);
        the validated shape is remembered (`gTwimShape`) so FIFO reads
        only ever pay the working shape's timeout.
      - **`PROBE twimdbg en= ev0= evsw= evA= amtA= toA= evB= amtB=
        toB= mode=`** — printed AFTER the attempt; mask bits:
        1=STOPPED 2=ERROR 4=TXSTARTED 8=RXSTARTED 16=LASTRX
        32=LASTTX. Link-naming map: `en≠6` → the ENABLE switch didn't
        take (hypothesis 2); `evsw` bit1 → switch-raised STOPPED
        (defect 1); `evA=04 + toA=1` → STARTTX ran but the
        LASTTX_STARTRX shortcut never fired; RX bits set but `amtA=0`
        → ADDRESS/protocol mismatch; `mode=2` → repeated start
        rejected, stop-between accepted (defect 2).
      - **us96 anomaly explained:** build-C's us96=3827 was a
        **single shot** while `drain-batch-us`/`tdata` are **min-of-3**
        — under BLE radio stalls (round 9's own analysis: radio
        windows add ~ms to multi-ms IRQ-driven reads) the two
        methodologies are not comparable. The three tdata loads
        measured *after* the TWIM attempt were normal (8135 ≈ 9163,
        −11 % noise), refuting a lasting stock-path side effect of the
        aps/TWIM changes. Round 10 measures us96 as **fastest of 3** —
        same methodology as tdata — so the next pair is
        apples-to-apples.
  **Expected after round 10: `PROBE twim=on id=24` (mode=1 or mode=2
  — whichever protocol the sensor accepts), `PROBE twimdbg en=6 …`
  with RX-completed flags (RXSTARTED+LASTRX+STOPPED, amt=1),
  `SELF_CHECK_… pfix=on pfall=0 tdata≈4500–5500,
  drain-batch-us≈5500–6500 keepup=ok` → `rate` ≈ 8000 per 5 s,
  `fifoOverflows` ≈ 0 — pending bench (not hardware-verified). If
  `PROBE twim=off` again, the twimdbg masks name the exact remaining
  link for round 11.**
  11. **Round 11 (parent bisection: shape B killed the board; shape A
      LASTTX debug):** four builds flashed against round 10:

      | build | change vs round 10 | result |
      |---|---|---|
      | 2 (`37fc6b1f`) | none (full round 10, A+B) | **DEAD** — 0 lines, no advertising |
      | 3 | chip-id validation call removed | BOOTS (10 lines) |
      | 4 | `ENABLE=0` step removed (validation intact) | **DEAD** → ENABLE=0 innocent |
      | 5 | shape B removed (0 + validation + A intact) | **BOOTS** + money line |

      Money line (build 5):
      `PROBE twimdbg en=6 ev0=0 evsw=0 evA=4 amtA=0 toA=1 evB=0
      amtB=0 toB=0 mode=0`. Readings: (a) `en=6` — the ENABLE=0-first
      switch takes; (b) `ev0=0 evsw=0` — no leftover events, the switch
      raises none (round-10's hypothesis-1 fix verified); (c) **`evA=4`
      = TXSTARTED only, `toA=1`** — shape A starts but LASTTX never
      fires within 10 ms, and no ERROR bit means no NACK (the sensor
      did not reject the address at the ACK level); (d) **shape B is
      the killer** — every wait inside B is micros()-bounded, so the
      wedge is below the software loops. B's only new operations vs the
      surviving build 5: `TASKS_STOP` on A's never-stopped transfer, a
      **second `STARTTX` and a `STARTRX` on an already-active TWIM state
      machine**, and `ENABLE=5` mid-transfer at teardown — ranked:
      second-STARTTX-on-active > STARTRX-on-active > STOP-on-stuck;
      the aftermath (wedged bus/state machine meeting the next stock
      I2C, or the undefined state at the mode switch) starves the board.
      (The 0-lines-vs-t=5s-probe timing stays a harness-side anomaly —
      builds 3/5 prove everything *before* the validation runs normally
      — documented, not modeled.)
      - **Shape B is out of the runtime path**, behind the compile-time
        `kTwimAllowShapeB = false` (code kept, cited to this
        bisection — unreachable in any flashed build). If a
        stop-between shape is ever needed, the evidence-backed design
        is **two separate transfers with a full teardown between
        phases** — never touching an active state machine.
      - **Shape A fixes (the evA=4 stall):** round 10 armed
        TXD/RXD/ADDRESS *before* the ENABLE 0→6 switch and re-armed
        only TXD after it — if the mode switch resets any channel
        register, `RXD.MAXCNT=0` at STARTTX hangs the sequence exactly
        as observed (started, byte never completes, no NACK). Now:
        capture PSEL at entry, rewrite PSEL+ADDRESS+TXD+RXD inside the
        **disabled window**, read everything back right after the
        switch (`pscl/psda/addr/rmax` — `rmax` is read BEFORE the
        re-arm: 0 ⇒ the switch wiped the RX channel ⇒ hypothesis (ii)
        confirmed), then re-arm **both** TXD and RXD again after
        `ENABLE=6`, immediately before STARTTX. Plus: **word-aligned
        DMA buffers** (`regAddrWord`, `chipIdWord`, `fastData_` via
        `alignas(4)`) — an unaligned TXD source the TWIM cannot fetch
        produces exactly evA=4; and teardown now clears **ERRORSRC**
        (write-1-to-clear) so a stale ANACK can never poison the next
        stock transfer.
      - **New evidence fields:** `shts` (SHORTS readback), `tamt`
        (TXD.AMOUNT — 0 = the TX byte never completed → address-phase
        stall; 1 = byte went out → event side), `errsrc`
        (ANACK/DNACK/OVERRUN), `evA2/tamt2/slow` — a diagnostic-only
        **100 ms extended window** after the primary timeout
        (validation only, never upgrades `ok`): `slow=1` = the
        transfer eventually completed (merely slow → next round widens
        the timeout); `evA2` unchanged after +100 ms = truly stuck
        (→ next round's two-phase redesign).
  **Expected after round 11: `PROBE twim=on id=24` (mode=1) with
  `rmax=1 addr=68 pscl/psda intact tamt=1 errsrc=0` — or, if still
  `twim=off`, the new fields (rmax/tamt/errsrc/evA2/slow) name whether
  the switch wiped config, the byte never moved, the sensor NACKed
  silently, or the transfer is slow-vs-stuck → then the two-phase
  teardown design. `SELF_CHECK_… pfix=on pfall=0 tdata≈4500–5500,
  drain-batch-us≈5500–6500 keepup=ok` → `rate` ≈ 8000 per 5 s,
  `fifoOverflows` ≈ 0 — pending bench (not hardware-verified).**
  12. **Round 12 (instance identification — the TWIM saga's root
      cause):** the round-11 money line named it — `pscl=FFFFFFFF
      psda=FFFFFFFF` = PSEL reset/Disconnected (CONNECT bit31 = 1 per
      `nrf52840_bitfields.h`: CONNECT_Disconnected=1) = **the pins were
      NEVER configured on the block this code drove.** Evidence that
      the wire lives on **TWI0 (0x40003000)**, not TWI1 (0x40004000):
      1. **TWI1.PSEL.SCL/SDA = 0xFFFFFFFF** — mbed's nrfx_twi writes
         PSEL at init, so Wire1 is not bound to TWI1;
      2. **TWI0.FREQUENCY (0x40003524) reads K400** and the only writer
         capable of putting K400 there is the Wire1.setClock path (our
         direct write always targeted 0x40004524 = TWI1);
      3. **the variant binds Wire1 to P0.14/P0.15** —
         pins_arduino.h `PIN_WIRE_SDA1=30/SCL1=31` →
         `g_APinDescription[30]=P0_14 "SDA2"`, `[31]=P0_15 "SCL2"`,
         PinNames.h `I2C_SDA1 = p14` — and the instance assignment is
         mbed's runtime pinmap (`pin_instance_i2c`; the shipped
         PinMap_I2C tables are weak/empty, so runtime registration
         order picks the instance) — rounds 9-11 then proved by PSEL
         which instance was actually configured.
      **This explains ALL prior TWIM evidence at once:** rounds 9-11
      configured/transferred on a pinless, unused block → `id=0`
      (validation ran where no pins exist), `evA=4 toA=1 tamt=0`
      (TXSTARTED fires in the peripheral's state machine, nothing
      drives SCL/SDA, LASTTX never comes, no NACK because there is no
      bus). `rmax=1` eliminated round-11's hypothesis (ii); `addr=68`
      was correct-but-on-the-wrong-block. Note `shts=0x1080` actually
      **matches** the written value (bit7 = LASTTX_STARTRX, bit12 =
      LASTRX_STOP per nrf52840_bitfields.h) — the "expected 0x006"
      reading was a bit-position misread; the SHORTS write itself
      landed.
      - **Retarget:** a SINGLE named constant `kTwiBase = 0x40003000`
        (static_assert against the MDK's `NRF_TWIM0_BASE`) now derives
        everything — `twimBurstRead`, the ENABLE switch, teardown, and
        `applyTwiClock`'s direct FREQUENCY write — and the NVIC line
        follows the instance (IRQ3 `SPIM0_SPIS0_TWIM0_TWIS0_SPI0_TWI0`;
        rounds 9-11 masked IRQ4, which belongs to the pinless TWI1 and
        never touched the stock path).
      - **`PROBE i2cmap` (three lines, printed BEFORE the transfer
        attempt — phase-line discipline):** raw PSEL.SCL/SDA, ENABLE and
        FREQUENCY from BOTH bases + the variant's authoritative PinName
        for the Wire1 pins + an `active=` classification (CONNECT bit).
        Expected: `t0` = small pin values with CONNECT=0 (low5 bits
        15/14 for P0.15 SCL / P0.14 SDA), `t0en=5`, `t0fr=0x6680000`;
        `t1pscl/t1psda=0xFFFFFFFF`, `t1en=5` (round 9-11 teardown
        residue on the pinless block — no pins, no transfers),
        `t1fr=0x6680000` (our own historical write to 0x40004524, read
        back by ourselves). If the dump ever disagrees with kTwiBase,
        the chip-id gate still protects the FIFO (a wrong block
        degrades to the proven `id=0` refusal).
      - **Round-12 hardening for the ACTIVE block:** a failed transfer
        now issues `TASKS_STOP` + a bounded 2 ms wait BEFORE teardown —
        round-10 had this (as shape B's first step) and round-11
        dropped it with shape B; without it the ENABLE=5 mode switch
        could land mid-transfer on the live bus.
      - **Corrected history (`applyTwiClock`):** rounds 6-11's claim
        that "mbed's setClock only caches the rate, so we write the
        register directly" was wrong on both halves — setClock DOES
        reach the hardware (TWI0.FREQUENCY = K400 proves it; the ~5 ms
        192-B read proves the wire was never at the nrfx 100 kHz init
        default), and the direct write targeted TWI1 (a no-op for the
        bus — round-6's `twi=6680000/6680000` showed BOTH bases at
        K400 because TWI0's came from setClock and TWI1's from our own
        write read back by ourselves). Renamed `applyTwiClock`; the
        direct write now targets `kTwiBase+0x524` as redundant
        hardening, confirmed by the probe's `twi=` readback.
      - **SELF_CHECK-vs-heartbeat batchUs discrepancy:** no level-wait
        exists in either number (poll() checks the INT1 GPIO level
        BEFORE the timer starts — round-6 verified). They measure
        different things: SELF_CHECK's `tdata`/`read`/`keepup` come
        from the **fastest of the 3** probe samples, while the
        heartbeat's `batchUs=<read>/<ext>` prints the **last** load's
        phase-1/phase-2 — under BLE radio stalls (round-9's analysis:
        radio windows add ~ms to multi-ms reads) last ≫ best is
        expected (7386–11259 vs best ≈ 6200 read-phase). Same shape,
        same fields — different sample, different phase slice.
      - **tdata 9163→5083:** the stock-path code is byte-identical
        between rounds 10 and 11 (the round-11 diff touched only
        twimBurstRead/validation/fastData_ alignment — all on the
        pinless TWI1 + IRQ4, provably disjoint from the stock path on
        TWI0 + IRQ3), so the improvement is **radio-stall variance,
        not a code side-effect** — corroborated by the 96-B
        single-shot staying stable across builds (3827 → 3830) while
        the 192-B best-of-3 moved 9163 → 5083: stall exposure scales
        with the read window. No cheap "last 15%" lever hides in the
        TWIM round-trips; the reliable path remains TWIM EasyDMA (byte
        movement in hardware, immune to mid-read IRQ preemption).
  **Expected after round 12: `PROBE i2cmap0 pscl=<small, CONNECT=0>
  en=5 fr=0x6680000` and `PROBE i2cmap1 pscl=0xFFFFFFFF …`, then the
  retargeted attempt on the RIGHT instance: `PROBE twim=on id=24` with
  `pscl/psda` showing real pins, `rmax=1 addr=68 tamt=1 errsrc=0` →
  `SELF_CHECK_… pfix=on pfall=0 tdata≈4500–5500, drain-batch-us≈5500–
  6500, keepup=ok` → `rate` ≈ 8000 per 5 s, `fifoOverflows` ≈ 0 —
  pending bench (not hardware-verified). If still `twim=off`, the
  i2cmap + twimdbg fields name the next step.**
- **Units:** protocol SI — accel **m/s²**, gyro **rad/s**, timestamps
  **ms since session start** on the tracker monotonic clock
  (protocol/README.md). The OpenSpec capture spec's g / deg-per-s wording is
  reconciled in favor of the normative protocol artifacts (README: "if a
  mirror and these artifacts disagree, this repository wins").
- **Frame:** the driver's Nano 33 BLE board frame; the bore-aligned frame is
  applied by the calibration routine (OpenSpec task 2.5, pending).
- **Timestamps:** monotonic per sample (each batch is clamped to never stamp
  earlier than the previous sample), so segmentation's gap check cannot see
  an unsigned wrap.
- **Sanitization:** every sample is sanitized before it can reach the ring
  (`sample_sanitizer.*`, host-tested): a sample with any NaN/Inf component
  is **dropped entirely** (never zero-filled, never forwarded), and finite
  out-of-range values are **clamped** to the configured ±16 g / ±2000 dps
  limits (the BMI270 chip can do ±16 g; the magazine-baseplate mounting
  needs that headroom for live-fire shocks — ±4 g clipped) and flagged. Dropped samples leave a sub-millisecond hole; the monotonic
  timestamp grid is preserved and real losses still count in
  `fifoOverflows`.
- **Saturation:** samples within ~2.5 % of a range limit set per-axis
  `satFlags` bits.
- **`fifoOverflows` — exact semantics:** a count of **discrete capture
  data-loss events**, not of gaps or loop iterations. Each event means at
  least **200 samples (125 ms at 1600 Hz) were produced but never
  delivered** by the FIFO (real overrun). The threshold exceeds any
  recoverable backlog (the BMI270 FIFO holds ~170 sample pairs / ~106 ms),
  so drain jitter and queued-but-eventually-delivered samples **never
  count**; the counter is **zeroed at every session start** (a boot starts
  session 0) and at rest it reads 0 indefinitely — any nonzero value is a
  real loss episode. Implemented by the host-tested `capture::LossDetector`
  (`sample_sanitizer.*`). Ring-buffer overflow drops are separately counted
  in the heartbeat's `dropped`.

## Segmentation triggers (OpenSpec task 2.2 remainder)

`segmentation.*` opens an event when one of five onset triggers holds its
threshold for `minOnsetSamples` (4 samples ≈ 2.5 ms @ 1600 Hz) and closes it
when the signal of **the trigger that opened the event** drops below its
release threshold, into the `postContextSamples` window (96 samples = 60 ms
@ 1600 Hz). One shared state machine — every trigger follows the same
open/close rules as the original rearward path, including the timestamp-gap
abort (> 4 ms) and the 256-sample window cap. Axes are the housing-spec
bore frame (**+X toward the muzzle, Y lateral, Z up**), indices in
`SegmenterConfig`:

| Trigger | Axis | Onset threshold (SI) | Sign convention |
|---|---|---|---|
| rearward | accel X | ≥ 29.4 m/s² (3 g) | symmetric (`fabsf`), historical `>=` (candidate open only) |
| lateral | accel Y | > 39.2 m/s² (4 g) | symmetric — spec writes “+/-4 g” |
| vertical | accel Z | < −29.4 m/s² (−3 g) | **sign-strict** — spec writes “< -3 g”; Z is up, so only a *downward* impulse opens it (a +Z spike must not) |
| yaw | gyro Z | > 10.472 rad/s (600 °/s) | symmetric — spec writes “+/-” |
| pitch | gyro Y | > 7.854 rad/s (450 °/s) | symmetric — spec writes “+/-” |

Release thresholds: the accel triggers fall back below
`exitAccelThresholdMps2` (9.81 m/s² = 1 g), the rate triggers below
`exitGyroThresholdRadS` (1.75 rad/s ≈ 100 °/s — tunable, sits between the
rest noise floor and the onset threshold).

- **Label = multi-phase shot pattern, not one peak pair**: an event is
  `recoil` only when `shot_pattern.analyzePattern` finds the full mechanical
  sequence inside the G45 model windows: firing impulse (rearward accel +
  pitch rotation), a quiet valley, slide rear impact near ~10 ms, quiet
  valley, and slide return near ~28 ms. Pre-shot trigger movement (small
  lateral/pitch disturbance) and post-return next-round feed bump are
  recorded as optional phase flags. Shaking or a single shock without the
  slide cycle stays `unknown`. The onset trigger still opens an event on
  any of the five crossings; the label is decided at close from the recorded
  window. Direction attribution remains app-side: no contract field added.
- **Axis indices are provisional** until the task 2.5 calibration (samples
  are still board-frame). The rearward-axis default moved `1 → 0`
  (bore-frame X): the old placeholder collided with the spec's Y = lateral
  axis and would have made the lateral trigger unreachable.
- **Lateral 4 g vs the ±16 g range**: the accelerometer now covers ±16 g
  (156.9 m/s²), so the 4 g lateral threshold sits well inside the range
  and is a provisional detection threshold, not a saturation edge. All
  segmentation thresholds still need calibration against real shots; the
  planned mount is beneath the pistol magazine base plate, so the rearward
  bore axis and expected shock levels must be measured there.
- **Host-tested, not hardware-verified**: `firmware/host-tests/`
  `segmentation_test.cpp` covers crossing-open / below-does-not / sign /
  close timing / labels for every trigger. No board or live-fire run has
  exercised these thresholds yet.

## Analytic shot / slide-cycle model (G45 profile)

`shot_model.*` is a pure host-tested first-order model, not a shot detector
yet. It converts a firearm + cartridge profile into predicted impulse,
spring work, minimum slide velocity, and timing so detection can later be
tied to physics instead of a fixed acceleration threshold.

Current `glock45Profile()` values:

- Official GLOCK 45 specs: barrel 102 mm, slide length 174 mm, slide width
  25.5 mm, overall 189 mm; 616 g empty, 860 g loaded (17+1).
- Community/aftermarket proxies (pending bench verification): stripped
  OEM G45/G19 Gen5 slide ~175 g (6.17 oz), slide travel ~28 mm (1.1 in),
  spring force 44.5 N at battery and 106.8 N full open (DPM G19/G45 Gen4-5
  captured system numbers used as a stock 18 lbf proxy).
- Cartridge default for the user's ~120 gr 9x19 practice ammo: 120 gr at
  360 m/s, 5.5 gr powder at 1200 m/s gas estimate.

Predicted at boot (also printed on the serial `shot-model` line): total
recoil impulse ~3.23 N·s, free pistol velocity ~3.75 m/s (~6.05 J),
spring work ~2.12 J, minimum slide velocity ~4.92 m/s, ideal half-cycle
~27.9 ms, rearward impact ~10.1 ms. The hand grip, mount stiffness, and
unmodeled friction change the measured amplitude; these are expected
budgets/timings, not thresholds.

### Multi-phase shot detector (`shot_pattern.*`)

`shot_pattern.analyzePattern()` runs over the recorded event window at
segment close (host-tested by `shot_detector_test.cpp`):

1. optional trigger-pull precursor: small lateral accel or pitch rate in
   the pre-shot context (`T` in the serial `phases=` field),
2. firing impulse: rearward-axis peak + pitch rotation peak (`S`),
3. slide rear impact inside the model window around ~10 ms (`R`),
4. slide return to battery inside the model window around ~28 ms (`B`),
5. optional next-round feed bump after return (`F`).

`T`/`S`/`R`/`B`/`F` are printed on the serial chunk line only when a
segment is labelled `recoil`; the heartbeat prints `shots=<confirmed>`.
Required phases are `S`, `R`, `B`; each impact needs a quiet valley before
it, timestamp gaps during the cycle reject the shot, and timing windows are
derived from the G45 `predictSlide` output. Thresholds remain provisional
until live-fire data under the magazine base plate is recorded.

## Contract framing & the golden cross-check

`contract_framing.*` hand-serializes `SegmentRecord`/`SyncChunk` in the
exact field order of `protocol/sync-contract.schema.json` (compact,
declaration order, every field always encoded) and computes
`contentHash = SHA-256` over the canonical segments bytes. Serialization is
hand-rolled (not ArduinoJson) because `contentHash` must be byte-identical
to the Kotlin contract encoder's `encodeDefaults` re-encoding — key order
and Java/Kotlin `Float.toString` number formatting are fixed by the
contract. `sha256.*` is a compact FIPS 180-4 implementation. The same
encoder accumulates the session record-summary claim.

The cross-language acceptance test encodes the golden segment fixture and
must reproduce the hashes pinned in `protocol/golden/` — including
byte-pinning `serializeChunk` against the golden chunk envelope files:

```sh
g++ -std=c++11 -Wall -Wextra -Werror -Ifirmware/recoil-tracker \
  firmware/host-tests/contract_golden_test.cpp \
  firmware/recoil-tracker/contract_framing.cpp \
  firmware/recoil-tracker/sha256.cpp \
  firmware/recoil-tracker/sample_sanitizer.cpp -o build/contract_golden_test
./build/contract_golden_test protocol/golden
# … GOLDEN_CROSSCHECK_OK 85962d4006fe826e266b9a2766cd4c4abb8bddbb7cb854bcf65f24636fc336fa
```

The firmware also runs the empty-list hash self-check at boot
(`SELF_CHECK_OK empty-list 4f53cda1…b945`).

## Verification (what covers what)

| Gate | Where | Covers |
|------|-------|--------|
| `arduino-cli compile` (this sketch) | CI `build-firmware`, run locally | codegen/link for the real target |
| `arduino-cli compile nano-serial-check` | CI `build-firmware`, `renode-check` | unchanged baseline sketch |
| `build/contract_golden_test` | CI `build-firmware`, run locally | canonical JSON + SHA-256 vs `protocol/golden/`, chunk byte-pin, record-summary hash, non-finite discard, sanitize/clamp, stamp monotonicity, loss-detector semantics incl. the sustained 280/s drain-rate deficit (host) |
| `build/segmentation_test` | CI `build-firmware`, run locally | the five onset triggers (rearward/lateral/vertical/yaw/pitch): crossing opens, below does not, sign conventions, close timing, unchanged recoil/unknown label rule (host) |
| Renode bench check | CI `renode-check` | **`nano-serial-check` only** — emulated UART/LED boot smoke |
| `protocol/validate.sh` | run locally (python3 + shasum) | golden hashes recompute byte-exactly |

Bench evidence from real hardware runs — the motion matrix (what was shaken and
what fired), the twelve throughput rounds, the confirmed rest/shake numbers, and
the BLE end-to-end runs — is recorded in
[`docs/hardware-test-matrix.md`](../docs/hardware-test-matrix.md), with the raw
serial/E2E logs under `docs/evidence/`.

**Renode does not run this sketch**: the bench model does not emulate the
BMI270 over I2C or the nRF52840 SoftDevice BLE stack, so the tracker's
hardware paths cannot be exercised there. On-target verification therefore
rests on the compile gates above plus the boot self-check printed over UART
once a board is available.

## Known limitations (skeleton — OpenSpec tasks 2.2–2.5 pending)

- Segmentation is **partially tuned (task 2.2 remainder)**: the rearward
  trigger (3 g + 3.5 rad/s flip signature → `recoil`, else `unknown`) plus
  the multi-axis triggers above (lateral 4 g, vertical −3 g sign-strict,
  yaw 600 °/s, pitch 450 °/s) are implemented and host-tested, with
  compile-only verification — **no bench tuning or hardware run has
  validated the thresholds**. Still open: the non-recoil classes (tremor,
  trigger-press, rack, mag-change, holster, bump), directional priors from
  handling geometry, and per-platform/ammo tuning.
- Bounded chunk queue (5 slots of 16 KiB) with no-spill behavior: queued
  chunks are acked sequentially and session-stop drains the whole queue
  before the terminal marker; a segment completed while the queue is full
  is **dropped and counted** (`segDropped` in the heartbeat and in
  identity's `discardedChunks`) and **is not added to the record-summary
  claim**, so transferred claims reconcile; the app re-reads identity on
  stop and treats increased `discardedChunks`/`fifoOverflows` as data loss
  needing recovery rather than a complete session.
  Large chunks are fragmented at the negotiated ATT MTU (up to 244 bytes),
  which keeps the queue draining quickly. Full multi-hour lossless storage
  (flash-backed retention) remains task 2.4.
- **FIFO overflow → garbage samples (root cause of a malformed chunk seen
  in live testing):** under violent motion the BMI270 FIFO overruns
  (`fifoOverflows` in identity), which can yield garbage readings. Defense
  in depth now: (1) capture sanitizes every sample (drop non-finite, clamp
  out-of-range), (2) serialization fail-closes — a chunk whose JSON cannot
  be built is discarded whole and counted in identity's `discardedChunks`
  (never notified, never logged), with the value formatted before its
  separator is written so a failed buffer cannot contain `,,`. The counters
  stay visible in identity/heartbeat; the live-capture drain is now a
  **bulk path** (see Capture → Drain, pending bench), and **the remaining
  cure for multi-chunk sync is the task-2.4 post-session bulk path**
  (sync while capture is stopped, so the FIFO cannot overrun during
  transfer).
- **Mid-send stall (root cause of a stalled transfer seen in live
  testing):** ArduinoBLE's notify path calls `HCI.sendAclPkt`, which
  busy-waits for TX credits (`while (_pendingPkt >= _maxPkt) poll();`) and
  ignores the transport write result — blasting all fragments back-to-back
  exhausted the credit pool and wedged the whole loop inside `writeValue`
  (no capture drain → `fifoOverflows` spike, no heartbeat, no control).
  Fixed by the paced async pump above: one fragment per loop pass with
  adaptive pacing keeps the credit pool from emptying, so capture,
  heartbeat, and control keep running for the whole transfer; blocked sends
  surface in `txStalls`. Long transfers still share the loop with live
  capture — the bulk drain (Capture → Drain) now catches the FIFO up
  within one pass after any send stall, and the task-2.4 post-session
  bulk path remains the clean long-term answer for multi-chunk sync.
- No calibration yet (task 2.5): samples are board-frame, not bore-frame.
- RAM: ~132 KB static of 256 KB (50 %) — chunk buffer (32 KB), ring
  (16 KB), segment store (~8 KB) dominate; all are named constants in the
  headers if they need tuning on real hardware.
