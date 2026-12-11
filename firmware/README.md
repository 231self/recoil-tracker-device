# recoil-tracker — firmware

Tracker firmware for the **Nano 33 BLE Sense Rev2** (nRF52840 + BMI270 IMU):
continuous 1.6 kHz motion capture, segmentation into contract records, and
BLE streaming of the **tracker sync contract** (`protocol/`, contractVersion
**1**).

## GATT UUIDs (mirror these in the apps' `BleDefinitions`)

**Service — Recoil Tracker (`52540001-0000-4d42-9a10-000000000000`)**

| # | Characteristic | UUID | Properties | Payload |
|---|----------------|------|------------|---------|
| 1 | identity | `52540002-0000-4d42-9a10-000000000000` | READ | `{"firmwareVersion":"0.2.0-dev","contractVersion":1,"labelEnumVersion":1}` |
| 2 | session | `52540003-0000-4d42-9a10-000000000000` | READ, WRITE | `SessionRecord` JSON: `{"sessionId":"s-…","phoneClockAnchor":{"offsetMs":0,"driftMsPerMinute":0.0}}` (app writes the real anchor at sync, firmware echoes it) |
| 3 | records | `52540004-0000-4d42-9a10-000000000000` | NOTIFY | `SyncChunk` JSON (see transport framing below) |
| 4 | control | `52540005-0000-4d42-9a10-000000000000` | WRITE | `SyncAck` JSON or a command JSON (below) |

Local name: **`RecoilTracker`**. Local device name/UUID changes are breaking
changes for the apps — bump deliberately (protocol README versioning policy).

### Control payloads (written by the app)

```jsonc
{"sessionId":"s-…","chunkIndex":0,"recordCount":1,"contentHash":"…","accepted":true}  // SyncAck
{"command":"resume","chunkIndex":0}     // re-send the retained in-flight chunk
{"command":"session-start"}             // start a new session (new sessionId)
{"command":"session-stop"}              // stop capture
```

### Records transport framing (GATT layer, not part of the contract JSON)

One `SyncChunk` is notified as: **first** a header notification
`#<chunkIndex>|<byteLength>`, **then** raw JSON slices of ≤ 20 bytes (the
minimum ATT payload, MTU 23 − 3) in order. The app concatenates until
`byteLength` bytes are received, parses the JSON, and acks via *control*.
The JSON never contains a leading `#` outside strings and generated ids are
`[A-Za-z0-9_-]`, so a notification starting with `#` is unambiguously a
header. Chunks are buffered until acknowledged; on `resume` the in-flight
chunk is re-sent.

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
5-second heartbeat (ring fill, drops, saturation, segments, chunk state).

## Capture

- **Rate:** BMI270 accelerometer **and** gyroscope ODR **1600 Hz** (the
  highest paired rate both channels support — the spec's 1.6 kHz), FIFO
  watermark interrupt (8-sample batch) on INT1; the loop drains the FIFO into
  a 512-sample ring buffer (320 ms). The stock Arduino_BMI270_BMM150 driver
  runs at 100 Hz, so the sketch subclasses it with a 1600 Hz config.
- **Units:** protocol SI — accel **m/s²**, gyro **rad/s**, timestamps
  **ms since session start** on the tracker monotonic clock
  (protocol/README.md). The OpenSpec capture spec's g / deg-per-s wording is
  reconciled in favor of the normative protocol artifacts (README: "if a
  mirror and these artifacts disagree, this repository wins").
- **Frame:** the driver's Nano 33 BLE board frame; the bore-aligned frame is
  applied by the calibration routine (OpenSpec task 2.5, pending).
- **Saturation:** accel ±4 g and gyro ±2000 dps ranges; samples within
  ~2.5 % of a range limit set per-axis `satFlags` bits; non-finite readings
  are zeroed and flagged.

## Contract framing & the golden cross-check

`contract_framing.*` hand-serializes `SegmentRecord`/`SyncChunk` in the
exact field order of `protocol/sync-contract.schema.json` (compact,
declaration order, every field always encoded) and computes
`contentHash = SHA-256` over the canonical segments bytes. Serialization is
hand-rolled (not ArduinoJson) because `contentHash` must be byte-identical
to the Kotlin contract encoder's `encodeDefaults` re-encoding — key order
and Java/Kotlin `Float.toString` number formatting are fixed by the
contract. `sha256.*` is a compact FIPS 180-4 implementation.

The cross-language acceptance test encodes the golden segment fixture and
must reproduce the hash pinned in `protocol/golden/`:

```sh
g++ -std=c++11 -Wall -Wextra -Werror -Ifirmware/recoil-tracker \
  firmware/host-tests/contract_golden_test.cpp \
  firmware/recoil-tracker/contract_framing.cpp \
  firmware/recoil-tracker/sha256.cpp -o build/contract_golden_test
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
| `build/contract_golden_test` | CI `build-firmware` | canonical JSON + SHA-256 vs `protocol/golden/` (host) |
| Renode bench check | CI `renode-check` | **`nano-serial-check` only** — emulated UART/LED boot smoke |
| `protocol/validate.sh` | run locally (python3 + shasum) | golden hashes recompute byte-exactly |

**Renode does not run this sketch**: the bench model does not emulate the
BMI270 over I2C or the nRF52840 SoftDevice BLE stack, so the tracker's
hardware paths cannot be exercised there. On-target verification therefore
rests on the compile gates above plus the boot self-check printed over UART
once a board is available.

## Known limitations (skeleton — OpenSpec tasks 2.2–2.5 pending)

- Segmentation is an **onset-detection stub**: 3 g rearward threshold +
  3.5 rad/s flip signature → `recoil`, otherwise `unknown`. Thresholds,
  directional priors, and the non-recoil classes (tremor, trigger-press,
  rack, mag-change, holster, bump) are task 2.2 tuning.
- One unacked chunk at a time: a segment completed while a chunk is in
  flight is **dropped and counted** (`segDropped` in the heartbeat). Full
  buffer-until-ack retention for multi-hour lossless sync is task 2.4.
- No calibration yet (task 2.5): samples are board-frame, not bore-frame.
- Live notify of a large chunk competes with FIFO drain; a very long notify
  burst can overflow the ring (counted in `dropped`). Post-session bulk
  sync (task 2.4) removes this pressure.
- RAM: ~132 KB static of 256 KB (50 %) — chunk buffer (32 KB), ring
  (16 KB), segment store (~8 KB) dominate; all are named constants in the
  headers if they need tuning on real hardware.
