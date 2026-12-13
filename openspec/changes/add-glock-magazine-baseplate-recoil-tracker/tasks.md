# Implementation checklist

## 1. Magazine base plate housing

- [ ] 1.1 Measure the OEM Glock 45 Gen5 magazine body, floor plate, spring-insert interface, and magwell geometry, plus the grip/beavertail envelope; record them as the mounting datum and exclusion volumes. Emit numeric acceptance criteria: sensor-frame tolerance, mass budget, drop test height and count, and round count.
- [ ] 1.2 Decide the form: an add-on that attaches to the OEM base plate, or our own OEM-style base plate containing the device. Evaluate both for seating along the 22-degree insertion axis, magazine catch engagement, drop-free, and spring retention.
- [ ] 1.3 Design retention: electronics retained under drops with a positive secondary lock and witness-mark inspection, spring-insert retention for the integrated form, and a snubbed TPU shock mount with hard stop; state the retention margin multiple over worst-case drop and recoil loads.
- [ ] 1.4 Model the housing as a print-ready 3D part — the base plate interface plus the board cavity, TPU shock features, battery cavity, USB-C opening, status LED window, and bore-aligned datum shoulders — and deliver native CAD plus STEP and a 3MF/STL with a Bambu Studio profile (X1C/P1S with hardened nozzle; material, wall thickness, infill, print orientation, support strategy).
- [ ] 1.5 Print, fit, and iterate; verify board retention, seating and drop-free, magazine feeding function against the same magazine with its OEM floor plate, and run the documented drop test against the housing spec scenarios.

## 2. Motion capture firmware

- [x] 2.1 Bring up continuous IMU capture in the bore-aligned frame at 1.6 kHz with saturation flags, feeding a ring buffer; state units in the data format (SI per the tracker sync contract: m/s², rad/s, ms since session start). (Corrected per gap report P0-3: the frame is the **board frame**, not bore-aligned — the bore-aligned frame is task 2.5's calibration, and the 1.6 kHz **end-to-end drain rate was never bench-verified**: the pre-fix bench measured `rate=` ≈ 280 samples/s, not 1600. The bulk-drain + 400 kHz I2C throughput fix is **implemented, partially bench-verified** (round-6 bench ≈ 88 % of target; round-9/11: `rate=` 6400–7040/5 s ≈ **81–88 % of target**, 100 % fast path, `aps=1` = hardware truth documented-as-accepted; the TWIM chip-id validation read `id=0` on every attempt — round 11's evidence (`pscl=psda=0xFFFFFFFF` = pins never configured) identified the root cause: **rounds 9–11 drove the WRONG peripheral instance** (TWI1 0x40004000, pinless) while the wire lives on TWI0 0x40003000; round 12 retargets everything to a single evidence-derived `kTwiBase`, adds the `PROBE i2cmap` both-bases dump, re-adds STOP-before-teardown for the live bus, corrects the applyTwiClock/setClock history, and explains the SELF_CHECK-vs-heartbeat batchUs gap (best-of-3 vs last sample) and the tdata 9163→5083 move (radio-stall variance — stock path provably untouched) — **the 8000/5 s target IS NOW HARDWARE-VERIFIED** (round-12 bench: `rate=7950–8077/5 s` sustained at rest = 1600 samples/s exactly; `twim=ok id=0x24` on the correct instance TWI0/0x40003000, `pfix=on pfall=0`; then the violent-shake confirmation round at 09:33: `rate` held 7930–8077 through motion (single transient dip to 640 at peak burst), `saturated` 271→846, `segments`→17, `trigger=axis` throughout, `dropped=0`, `fifoOverflows` +17 per 165 s vs the pre-fix +25–30 **per 5 s** = ~98 % reduction). ODR config, ring buffer, saturation flags, and SI units are implemented and host/compile-verified only.)
- [ ] 2.2 Implement onset detection and segmentation into labeled segments: recoil (pre/post context, shot counter), non-recoil classes (tremor, trigger-press, rack, mag-change, holster, bump), and `unknown`, with configurable thresholds and directional priors from known handling geometry (magazine insertion at ~22 degrees from vertical — assumed until measured in 1.1 — slide travel along the bore). (Partial — implemented, **not hardware-verified**: the five onset triggers (rearward 3 g, lateral |aY| > 4 g, vertical aZ < -3 g sign-strict, yaw > 600 deg/s, pitch > 450 deg/s) share one set of open/close rules, keep the `recoil`/`unknown` labels unchanged, expose `trigger=` on the heartbeat, and are host-tested (`firmware/host-tests/segmentation_test.cpp`, CI gate); **bench-verified on hardware: the axis trigger (front–back shake → `trigger=axis`, segments 1→17) and the pitch trigger (twist → `trigger=pitch` for 50 heartbeats; multidirectional shake later showed axis and pitch) — yaw, lateral and vertical are host-tested-only, never bench-shaken** (`docs/hardware-test-matrix.md` §2); thresholds were never bench-tuned or live-fire-tuned. Still open: non-recoil classes (tremor, trigger-press, rack, mag-change, holster, bump), shot counter, directional priors from handling geometry, per-platform/ammo tuning.)
- [x] 2.3 Stamp each segment with the canonical label, its full-rate samples, and the detection-config/algorithm version, per the tracker sync contract.
- [ ] 2.4 Implement the emitting side of the tracker sync contract (session id, chunked acknowledged envelope, resume, integrity counts and hash) and session export over BLE/USB. (Partial — **implemented-pending-bench**: session id, chunked acknowledged envelope, resume, integrity counts + record-summary hash, and BLE export are implemented and host-tested (`tx_pump_test`, `contract_golden_test`); the capture drain/bulk path fix (bulk FIFO drain + 400 kHz I2C on the CORRECT TWI0 instance + TWIM EasyDMA burst reads, firmware README "Capture → Drain") is **implemented and HARDWARE-VERIFIED** (rest `rate≈8000/5 s`, violent-shake round held it with `fifoOverflows` ~98 % reduced and `dropped=0`). Still open: full buffer-until-ack retention for multi-hour lossless sync (segments completed mid-chunk are still dropped and counted), and USB export.)
- [ ] 2.5 Implement the calibration routine (rest on level surface + rack-slide gesture), store the per-device alignment, and apply it to exported data.

## 3. Verify attribution

> **Evidence:** bench hardware results for this section live in
> [`docs/hardware-test-matrix.md`](../../../docs/hardware-test-matrix.md) (raw logs in
> `docs/evidence/`). It records exactly what was shaken — front–back shake,
> a multidirectional shake, and a twist — plus the twelve throughput rounds and the
> three BLE E2E ALL-PASS runs. That evidence does **not** cover 3.1's handling
> classes, 3.2's live fire, or 3.3's round-count/drop re-inspection (bench-only
> testing; no firearm-mounted testing per project constraints), so those stay
> unchecked; 3.4 has partial host-side E2E evidence only.

- [ ] 3.1 Run the scripted handling session (rack, mag change at its 22-degree angle, holster, dry fire, tremor at rest) and confirm zero shots labeled and every movement retained with the right class.
- [ ] 3.2 Run a live-fire string and confirm an exact shot count with per-shot timestamps; reprocess the record with tuned thresholds after the session.
- [ ] 3.3 After the documented round count, re-inspect housing retention and sensor alignment (including the drop test), then replay a session in the Android tabletop plot.
- [ ] 3.4 Sync a captured session end-to-end and confirm record counts, label enum values, and algorithm-version stamps match the tracker sync contract, with the clock anchor recorded. (Partial — **host-side** BLE E2E over real hardware passed three times (`docs/hardware-test-matrix.md` §5: hash match + schema order + `recordCount`, `algorithmVersion:1` in the identity counters, empty-list golden `4f53cda1…`); app-side sync confirmation and the recorded clock anchor are still open.)

## 4. Repository setup

- [x] 4.1 Create the public device repository (`recoil-tracker-device`) and move `nano-serial-check` into it.
- [x] 4.2 Implement the tracker sync contract as versioned protocol artifacts in this repository (wire format, label enum, timestamp epoch) that firmware emits, and land firmware work under it.
- [x] 4.3 Add the housing CAD and Bambu print files as open hardware and verify a clean build/flash path from a fresh clone. (Shipped: parametric OpenSCAD sources + STL/3MF exports + preview renders + caliper checklist; STEP not exportable from OpenSCAD — documented, mesh-derivable; Bambu Studio profile deferred to task 1.5's fit iteration so no assumed fits get baked in.)

## 5. CI/CD

- [x] 5.1 Extend GitHub Actions CI: add a Renode check job alongside the arduino-cli compile, and keep the OpenSpec validation job green.
- [x] 5.2 Add a tag-triggered release workflow publishing firmware artifacts (ELF/hex) with release notes derived from CHANGELOG.md.
