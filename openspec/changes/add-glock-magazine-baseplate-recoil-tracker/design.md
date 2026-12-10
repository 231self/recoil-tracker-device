# Design

## Context

The device is a Nano 33 BLE Sense Rev2 (nRF52840, BMI270 6-axis IMU, ~45 x
18.5 mm) carried on a Glock 45 Gen5 MOS wearing a Vortex Defender ST optic
(DeltaPoint Pro footprint on the MOS cut), printed on a Bambu Lab printer.
The Android tabletop plot will become the playback surface for captured
sessions. The
hard part is not detecting big shocks; it is attributing motion correctly,
because a live session contains many non-recoil minor movements that must be
recorded, labeled, and never miscounted.

## Goals

- A printable housing that holds the board and battery at the slide cover
  plate position with a bore-aligned sensor frame.
- Continuous motion capture in which recoil events and all other movement
  coexist as labeled data.
- Detection tunable without recompiling, and raw record reprocessable.

## Decisions

**Recoil is a labeled segment of a continuous record, not the only thing we
record.** Capture always runs into a ring buffer; detection only segments
and labels. Nothing gates recording on detection, so tremor, trigger press,
racking, mag changes, holstering, and bumps are preserved by construction.

**Labels come from one canonical enum.** `recoil`, `non-recoil` classes,
and `unknown` are distinct values defined by the tracker sync contract;
every segment carries its label, full-rate samples, and the
detection-config/algorithm version that produced it.

```
   IMU (accel ±8 g, gyro ±2000 dps, 1.6 kHz)
        │
        ▼
   continuous ring buffer ──── preserves EVERYTHING (raw)
        │
        ▼
   onset detection (gyro energy + accel jerk, bore frame)
        │
   ┌────┬───────────────┬────────────────┐
   ▼    ▼               ▼                ▼
 recoil non-recoil     unknown       (everything is
 label  label          label         segmented & labeled)
 (pre/  (class:         (never a shot;
  post  tremor,          surfaced for
  ctx,  trigger-press,   review)
  shot  rack, mag-change,
  ++)   holster, bump)
```

**Classify in the bore-aligned frame by signature shape.** Recoil has a
sharp onset (< ~5 ms), rearward acceleration on X, and a muzzle-flip pitch
rotation, with recovery over ~100-300 ms. Handling movements differ in
shape: racking is a slower, longer pitch rotation; a mag change is a strong
but directional impact along the magazine insertion axis — a Glock mag
inserts at about 22 degrees from vertical along the grip, so its signature
is a sharp impulse with a known axis ratio, not the rearward-plus-flip
pattern of a shot; a trigger press is a small, brief disturbance without
rearward translation; tremor is low-amplitude, oscillatory, and has no
onset. Rules first (thresholds on onset sharpness, peak gyro pitch rate,
duration, axis ratios), because rules are auditable and tunable. Known
handling geometry acts as directional priors for each class: magazine
insertion at ~22 degrees from vertical (assumed until measured on the G45
Gen5 magazine in task 1.1), slide travel along the bore, holster drag
diagonal-down. The raw record keeps every sample so a classifier can be
re-run or later trained offline. Segments the rules cannot classify
confidently get the `unknown` label of the canonical enum: retained,
surfaced for review, never silently dropped or guessed into the shot count.

**Lean on the gyro; expect accelerometer saturation.** The BMI270
accelerometer tops out at ±8 g and slide-bottoming impacts exceed that. Saturation
therefore becomes a *feature* of the recoil signature (saturation flags
plus gyro peak) rather than corrupted data, and the flip signature comes
from the ±2000 dps gyro. Sampling at 1.6 kHz on both sensors keeps onset
sharpness measurable.

**The housing defines the sensor frame.** The printed part locates the
board with datum shoulders so the IMU axes are known relative to the bore:
X toward the muzzle, Y lateral, Z up. Firmware consumes this frame
directly; a calibration routine (rest-on-table + rack-slide gesture) can
estimate residual misalignment per unit.

**Shock-manage the board.** The housing grips the board through TPU
grommets or a TPU liner to attenuate high-frequency shock — slide ringing
through the frame, magazine seating impacts, and above all reload drops —
while keeping the low-frequency rigid-body motion (the actual recoil
signal) intact. Rigid motion below ~500 Hz passes; kilohertz ringing is
damped. Battery is captured in a foam-lined cavity with strain relief; USB-C
stays reachable.

**The device lives in the magazine base plate.** Two forms are evaluated:
an add-on that attaches to the OEM base plate, or our own OEM-style base
plate that contains the device. The magazine base plate is the right home
because the magazine — not the pistol — is what gets modified: no
reciprocating slide mass, no recoil-spring caveat, optic and sights
untouched, holster compatible, and the 22-degree insertion axis doubles as
the seating and calibration axis. The sensor now measures frame/grip
motion — the recoil of the gun-in-hand system — which is the signal the
product wants. The dominant mechanical abuse case is no longer slide shock
but reload drops onto hard surfaces and magazine seating reliability, so
retention is an evaluated property: bound worst-case drop and recoil loads,
set preload with a positive secondary lock, make preload loss inspectable
(witness marks), and bench-test printed variants before live-fire
evaluation. For the integrated form, the base plate must retain the
magazine spring insert exactly like the OEM floor plate — its failure mode
is magazine disassembly on drop. Safety and local law are explicit
checklist items before any live-fire step.

**Keep the grip and magwell envelope clear.** The magazine insertion axis
(about 22 degrees from vertical) is now the device's own seating axis: the
housing must seat fully, engage the magazine catch, and drop free. The grip,
beavertail, and magwell define the exclusion volumes, and insertion/removal
is also a calibration motion whose axis the firmware knows. The optic no
longer constrains the design at all — the device never approaches it.

**The phone is the system of record; the tracker captures and labels.** All
records are transmitted to the phone and all calculations run on the phone.
The tracker's firmware stays lean: continuous capture, ring-buffer
buffering until sync, onset detection, and labeling. It streams and
bulk-syncs raw samples plus labels to the phone, which persists them and
does cleansing, calculations, strings, insights, and reprocessing. Nothing
on the tracker depends on long-term storage.

**Storage on the nRF52840 is transient.** Full 1.6 kHz raw (accel + gyro,
12 bytes/sample) is ~19 kB/s — too much to lose to BLE hiccups, so the
ring buffer absorbs disconnections until sync completes. Once the phone
holds the session, the tracker's buffer is disposable; the session's raw
record lives on the phone and stays reprocessable there. Full-fidelity
streaming to the Android app happens over BLE/USB when connected.

## Risks and verification

- Misattribution (a rack counted as a shot, or a shot lost) is the core
  failure mode. Verify against a scripted handling session (rack, mag
  change, holster, dry fire, tremor at rest) with a hard expectation of
  zero shots, and a live-fire string with an exact shot count.
- Printed-part creep, retention loss, or magazine disassembly on drop is
  the primary mechanical failure mode: verify with a documented drop test,
  witness-mark inspection, and re-check of sensor alignment; PAHT-CF/PA6-CF
  or PC blend, correct orientation, a snubbed TPU mount with hard stop, and
  creep-immune retention (metal fastener) are the mitigations.
- Magazine reliability is now in scope: seating, drop-free, and feeding
  must be tested against the same magazine with its OEM floor plate.
- Added magazine-base mass changes reload handling and mag ejection; verify
  drop-free behavior and weigh the assembly against a stated budget.
- Sensor saturation hides amplitude: keep saturation flags and gyro data so
  segments remain classifiable and reprocessable.
