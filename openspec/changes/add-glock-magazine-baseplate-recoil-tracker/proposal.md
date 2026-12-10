# Add a Glock magazine base plate recoil tracker

## Why

The project builds a recoil tracking device on the Nano 33 BLE Sense Rev2. To
be useful, the board must live on the pistol in a housing that survives
recoil and abuse, and the motion data must distinguish actual recoil from the
many small movements that happen around it. A shooter's session is full of
non-recoil motion — pre-shot sway, trigger press, grip settling, slide
racking, magazine changes, holstering, bumps and transport — and none of it
should be lost or mistaken for a shot.

## What Changes

- Plan a 3D-printable Glock magazine base plate housing, printable on a
  Bambu Lab printer, that carries the Nano 33 BLE Sense Rev2 and its
  battery — either attached to the OEM base plate or as our own OEM-style
  base plate that contains the device. It rides the magazine of a Glock 45
  Gen5 MOS (Vortex Defender ST optic), so nothing touches the slide or the
  fire-control system and the pistol's reciprocating mass is unchanged.
- Define a motion capture pipeline that records continuously, detects and
  labels recoil events, and retains non-recoil minor movements as first-class
  labeled data instead of discarding them or counting them as shots.
- Align the sensor frame with the bore axis so recoil has a known signature
  (rearward acceleration, muzzle flip) while handling movements have distinct
  signatures.

## Capabilities

### New Capabilities

- `magazine-baseplate-housing` defines the printable magazine base plate
  housing: what it carries, how it seats in the magwell, what printing
  process and materials it assumes, and what access, magazine function, and
  drop/recoil survivability it must provide.
- `recoil-motion-capture` defines continuous IMU recording, recoil event
  detection and labeling, and the retention and labeling of non-recoil
  movements.
- `tracker-sync-contract` defines the normative, versioned wire protocol
  this repo owns and the firmware emits: session identity, transfer
  envelope, timestamps, canonical label enum, and provenance stamps. The
  private apps repository consumes it and must not fork it.

### Modified Capabilities

## Impact

- Hardware: a printed magazine base plate housing plus the Nano 33 BLE
  Sense Rev2 and a small LiPo battery. The magazine — not the pistol — is
  modified, so the pistol stays factory and the slide carries no added
  mass. The device rides one specific magazine, which the data model may
  need to track.
- Firmware: capture, ring buffering, event segmentation, and motion
  labeling on the nRF52840.
- Repositories: this change's implementation lands in the **public device
  repository** — firmware, the tracker sync contract (the normative wire
  protocol shared with the apps), bench sketches like `nano-serial-check`,
  and the housing CAD/print files. The apps and product planning live in a
  separate **private** repository.
- The Android tabletop plot becomes the later playback surface for captured
  sessions; nothing in `tabletop-motion-playback` changes now.
- Safety and compliance are first-class constraints: this is a sensing
  accessory on a magazine, not a fire-control part, and the plan keeps it
  that way.

## Open questions

- Form: an add-on that attaches to the OEM base plate, or our own
  OEM-style base plate that contains the device? Both must seat along the
  22-degree insertion axis, catch, drop free, and retain the spring insert.
- Which magazines carry the device — one dedicated magazine per session, or
  per-magazine device units — and should the data model track magazine
  identity and ammo together?
- How much retention margin is enough — what multiple over worst-case drop
  and recoil loads, and what inspection cadence do we require?
- BLE throughput during a live session vs. post-session bulk sync.
