# Hardware test matrix and bench evidence

Evidence record for gap report **P0-4** ("no hardware test matrix; bench evidence
undocumented"). Every number here is transcribed from this session's bench rounds;
raw logs are committed under [`docs/evidence/`](evidence/). Where a figure comes
from the session summary rather than a committed log — or where the two disagree —
the row says so. Nothing in this file is inferred or extrapolated.

**Testing regime:** bench-only — **no firearm-mounted testing** (project
constraint). "Verified" below means hand-shaken/twisted on a bench, never
live-fire.

## 1. Hardware under test

| Item | Value |
|---|---|
| Board | Arduino Nano 33 BLE Sense Rev2 (nRF52840; BMI270 accel/gyro; BMM150 magnetometer) |
| USB device (host) | `/dev/cu.usbmodem11201` (macOS) |
| FQBN | `arduino:mbed_nano:nano33ble` |
| Arduino core | `arduino:mbed_nano@4.6.0` |
| Firmware flashed | `0.2.0-dev` (the identity JSON `firmware` field), built from commits through `38b0539` |
| Bench logs | [`evidence/serial-watch.log`](evidence/serial-watch.log), [`evidence/final-e2e.log`](evidence/final-e2e.log) |

## 2. Verified motions matrix (what was shaken, what fired)

| Motion (bench) | What fired | Labels observed | Status |
|---|---|---|---|
| Front–back (rearward-axis) shake | `trigger=axis`; segments 1 → 17 across the violent-shake round; `saturated` up to 846 | `recoil` when the flip gyro signature is present alongside the rearward ≥ 3 g peak, otherwise `unknown` | **bench-verified** ([serial-watch.log](evidence/serial-watch.log)) |
| Multidirectional shake | Earlier rounds: **0 segments** — the motion stayed below the +X threshold, by design (the stub fired +X only until the multi-axis triggers landed). Later rounds: `trigger=axis` **and** `trigger=pitch` both seen on hardware | — | **bench-verified for axis and pitch** |
| Twist | `trigger=pitch` fired and held for **50 heartbeats** | `unknown` (no rearward accel peak → no `recoil`) | **bench-verified** |
| Multi-axis thresholds: lateral +Y > 4 g, vertical Z < −3 g, yaw > 600 °/s | not exercised by a bench shake | — | **host-tested only** (`segmentation_test.cpp`, CI) — yaw/lateral/vertical are *not* bench-shaken |
| Multi-axis threshold: pitch > 450 °/s | host-tested *and* seen firing on hardware (twist round) | — | **bench-verified** (trigger fires; threshold itself never tuned on the bench) |

Bench-verified triggers on hardware: **axis (rearward accel) and pitch (gyro Y)**.
Yaw, lateral, and vertical: host-tested only.

## 3. Throughput evolution (gap report P0-3, one line per round)

| Round | Change | Result |
|---|---|---|
| pre-fix | one 8-sample batch per loop pass, I2C at the 100 kHz default | **280 samples/s** (`rate=` ≈ 1300–1500 per 5 s) |
| 1 | bulk FIFO drain + `Wire1.setClock(400000)` | **819/s** |
| 2 | watermark fast path (INT1 pure FWM level, 16-pair batch) | **742/s** (3712 per 5 s) |
| 3 | probes + byte-rate arithmetic | bus **proven 400 kHz by byte-rate** (round-2's "eliminated by arithmetic" claim was wrong) |
| 4 | `BMI2_W_FIFO_EMPTY` is a warning, not an error — extractor check fixed | fast path **finally active**, `pin=ok` |
| 5 | crash hardening: drain probe moved after heartbeat #1, phase lines, hard clamp, host `fifo_boundary_test` | board boots unconditionally; heartbeat-first probe |
| 6 | pass cadence `kMaxBatchesPerPass` 32 → 8 | pass cadence fixed (loop no longer blocked ~333 ms) |
| 7 | advanced-power-save root cause | the sensor's config dance **re-enables APS** after every config write |
| 8 | parent hardware bisect (builds 2–5) | **`aps` calls = boot killer** (build-C evidence); transaction timers innocent |
| 9 | `bmi2_set/get_adv_power_save` removed from the runtime path; TWIM EasyDMA attempt | `aps=1` = hardware PWR_CONF truth (documented-accepted); TWIM chip-id validation read **`id=0`** |
| 10 | TWIM debug probes (`twimdbg` masks) | **shape B identified as the board-wedge** (killed the build in bisection) |
| 11 | PSEL readback added | **`PSEL = 0xFFFFFFFF`** — pins never configured on the driven block |
| 12 | **wrong-instance root cause** | active bus = **TWI0 @ 0x40003000**; rounds 9–11 drove the dead, pinless **TWI1 @ 0x40004000**; everything retargeted via one `kTwiBase` constant |
| final | round-12 build on hardware | **`twim=ok id=0x24`**, `pfix=on pfall=0`, **`rate ≈ 8000/5 s`** |

The full narrative per round (probes, register read-backs, expected-vs-actual) is in
[`firmware/README.md`](../firmware/README.md) → Capture → Drain.

## 4. Confirmed bench numbers (final build)

| Metric | Value | Source |
|---|---|---|
| Rest capture rate | `rate=` **7950–8077 per 5 s ≈ 1600 samples/s** (the committed log window spans 7928–8077; 7928 is the window's minimum) | session summary + [serial-watch.log](evidence/serial-watch.log) |
| Violent-shake round (2026-12-13 ~09:33, ~165 s window) | `rate` held **7930–8077** through the motion; transient dips at the peak burst: **640** (deepest — the session summary recorded this as the single dip) plus **1934** and **896** in the same burst (log-derived; the two extra dips are visible in the committed log and the summary's "single dip" wording is imprecise) | [serial-watch.log](evidence/serial-watch.log) |
| Saturation | `saturated` **271 → 846** | [serial-watch.log](evidence/serial-watch.log) |
| Segments | **7 → 17** | [serial-watch.log](evidence/serial-watch.log) |
| Trigger | `trigger=axis` on **every heartbeat** in the window (43/43 log lines) | [serial-watch.log](evidence/serial-watch.log) |
| Ring drops | `dropped=0` throughout | [serial-watch.log](evidence/serial-watch.log) |
| FIFO overflows | **+17** over the round (`fifoOverflows` 164 → 181; ≈ +17 per 165 s ≈ 0.10/s) vs pre-fix **+25–30 per 5 s** → **≈ 98 % reduction** | [serial-watch.log](evidence/serial-watch.log) |
| Chunk / TX state | `chunk=inflight`, `tx=blocked/0/0` — no BLE central was attached during the serial capture | [serial-watch.log](evidence/serial-watch.log) |
| Segment drops | `segDropped` 6 → 16 with `segment dropped (chunk in flight)` lines — the single-in-flight-chunk design without acks (task 2.4 open) | [serial-watch.log](evidence/serial-watch.log) |

## 5. BLE end-to-end evidence (three ALL-PASS runs on real hardware)

| Run | Result | Details | Evidence |
|---|---|---|---|
| (a) early BLE E2E | **ALL PASS** | `contentHash` `f4533f296ba99163f6d1151cf01fbbc9d27499f2322eb70aebb17374a50169e6`, 6396 B, `recordCount` 1, schema field order exact, **0 stall recoveries** | session-recorded only — the raw log was not preserved |
| (b) final BLE E2E | **ALL PASS** | `contentHash` `a7a4d8f6f76fe09a04a6c6c6a8bf562fb6c2fd2c60583fd028f4af36f409002c`, 6438 B, trigger-firmware build, **2 stall recoveries**, `txStalls` observable (=1), host `sha256(segments)` == device `contentHash`, `recordCount` 1 == 1 segment, labels `['unknown']` | [evidence/final-e2e.log](evidence/final-e2e.log) |
| (c) empty-record golden | **PASS** | record-summary SHA-256 = `4f53cda18c2baa0c0354bb5f9a3ecbe5ed12ab4d8e11ba873c2f11161202b945` — the pinned golden for `[]` (firmware boot self-check `SELF_CHECK_OK empty-list 4f53cda1…`) | `protocol/golden/` + firmware README |
| original 7-field GATT surface | **ALL PASS** | service `54524b00-0001-4000-8000-54524b53594e`, five characteristics (identity, session, record-summary, record-data, control), identity/session/summary JSON formats | session-recorded (normative: [`protocol/gatt-binding.md`](../protocol/gatt-binding.md)) |

Session IDs seen on hardware: `s-0000000f-a29eb7a515f1f68e` (early rounds),
`s-0000000f-c55d6d2ad1181ada` (final rounds — the one in [serial-watch.log](evidence/serial-watch.log)).

## 6. Known limitations (honest rows)

| Limitation | Status |
|---|---|
| yaw / lateral (+Y 4 g) / vertical (Z −3 g) triggers | host-tested only — **not bench-shaken**; only the axis and pitch triggers are bench-verified |
| Multi-hour lossless retention | **open** (task 2.4): a segment completed while a chunk is in flight is dropped and counted (`segDropped`), not retained |
| USB export | **open** |
| `aps=1` | advanced power save enabled in the hardware PWR_CONF — **documented-accepted** |
| Magnetometer (BMM150) | **unused** — no absolute heading |
| Firmware `v0.1.0` git tag | holds an old bench ELF, not tracker firmware — **release hygiene**, tracked as a separate gap |
| Testing regime | **bench-only — no firearm-mounted testing** per project constraints (so tasks 3.2/3.3 cannot be evidenced here) |

## 7. Evidence files (provenance)

Copied verbatim from `/tmp` on 2026-12-13; file mtimes preserved:

| File | Captured | Contents |
|---|---|---|
| [`evidence/serial-watch.log`](evidence/serial-watch.log) | 2026-12-13 09:34 | 43 heartbeats + segment-drop lines of the violent-shake round (session `s-0000000f-c55d6d2ad1181ada`), source of §4 |
| [`evidence/final-e2e.log`](evidence/final-e2e.log) | 2026-12-12 18:20 | BLE E2E run (b): 6438 B chunk, hash match, `RESULT: ALL PASS` |
| [`evidence/gap-report.md`](evidence/gap-report.md) | 2026-12-12 17:32 | the gap review that raised **P0-4** (covers this repo and the private apps repo; contains no literal credentials) |

## 8. What this matrix does *not* evidence

Tasks 3.1 (scripted handling classes), 3.2 (live fire), and 3.3 (round-count /
drop-test re-inspection) remain **unevidenced** — the bench motions above are
shakes and twists only. Task 3.4 has partial host-side E2E evidence (§5) but no
app-side sync confirmation and no recorded clock anchor.
