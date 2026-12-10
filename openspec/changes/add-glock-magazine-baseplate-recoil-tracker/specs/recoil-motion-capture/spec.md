# Recoil motion capture

## Purpose

Record pistol motion continuously and attribute it correctly: label recoil
events as shots while retaining the many non-recoil minor movements as
first-class labeled data, so nothing is discarded and nothing is miscounted.

## ADDED Requirements

### Requirement: Continuous motion capture

The device SHALL record IMU motion continuously during a session, not only
around detected events. Minor movements SHALL appear in the session record
with timestamps, even when no recoil is detected.

#### Scenario: Quiet session

- **WHEN** the user carries, draws, and dry-fires the pistol without live
  fire
- **THEN** the session record contains the movements with their timestamps
  and no recoil events

#### Scenario: Movement around a shot

- **WHEN** the user settles the grip, fires one shot, and re-acquires the
  sight picture
- **THEN** the record contains the settling movement, the recoil event, and
  the recovery movement as separately labeled segments

### Requirement: Recoil event detection and labeling

The device SHALL detect recoil events from their physical signature — a
sharp onset with rearward acceleration and muzzle-flip rotation in the
bore-aligned sensor frame — and SHALL label them as recoil with pre-trigger
and post-event context. Detection SHALL remain robust when the
accelerometer saturates, using gyroscope data for the flip signature.

#### Scenario: Label one shot

- **WHEN** one live round is fired
- **THEN** exactly one recoil event is labeled, with context covering the
  moments before and after the shot

#### Scenario: Rapid strings

- **WHEN** a rapid string of shots is fired
- **THEN** each shot is labeled as its own event at its own timestamp

### Requirement: Non-recoil movements are retained and labeled

The device SHALL retain non-recoil movements — including pre-shot sway and
tremor, trigger press, grip adjustment, slide racking, magazine changes,
holstering, transport bumps, and environmental vibration — in the session
record, labeled as non-recoil with a movement class where the classifier can
determine one. The device SHALL NOT discard these movements and SHALL NOT
count them as shots.

#### Scenario: Handling movements are not shots

- **WHEN** the user racks the slide, inserts a magazine, and holsters the
  pistol in one session
- **THEN** each movement is recorded and labeled non-recoil, and the shot
  count remains zero

#### Scenario: Magazine insertion is not a shot

- **WHEN** the user inserts or strips a magazine
- **THEN** the movement is recorded and labeled non-recoil, and its impulse
  is recognized along the magazine insertion axis (about 22 degrees from
  vertical on a Glock), not as rearward recoil with muzzle flip

#### Scenario: Dry-fire click is not a shot

- **WHEN** the user dry-fires
- **THEN** the trigger-press and striker-click motion is recorded and
  labeled non-recoil

#### Scenario: Minor tremor at rest

- **WHEN** the user holds the pistol at rest and the hand trembles
- **THEN** the tremor is present in the session record as non-recoil motion

### Requirement: Configurable detection thresholds

Recoil detection thresholds and segmentation windows SHALL be configurable
per platform and ammunition, without recompiling, so that detection can be
tuned when minor movements or recoil strength vary.

#### Scenario: Tune after a session

- **WHEN** a session shows missed or extra recoil events
- **THEN** the user can adjust thresholds and reprocess the retained motion
  record without losing data

### Requirement: Session data with bore-aligned units

Session data SHALL use the bore-aligned sensor frame and stated units:
acceleration in g, angular rate in degrees per second, and timestamps in
milliseconds since session start on the tracker's monotonic clock (clock
domain and envelope defined by the tracker sync contract).

#### Scenario: Data handoff

- **WHEN** a session is exported
- **THEN** every sample and label carries the frame, units, and timestamp
  needed to replay it in the Android plot

### Requirement: Segment provenance

Each labeled segment SHALL carry its label from the canonical label enum,
its full-rate samples, and the detection-config/algorithm version that
produced the label, so app-side reprocessing lineage is complete.

#### Scenario: Version travels with the label

- **WHEN** a session is synced to the app
- **THEN** every segment arrives with its algorithm version and full-rate
  samples, matching the tracker sync contract

### Requirement: Sensor frame calibration

The device SHALL provide a calibration routine — rest on a level surface,
then a rack-slide gesture — that estimates residual misalignment between
the sensor frame and the bore frame. The result SHALL be stored per device
and applied to exported data.

#### Scenario: Calibrate a unit

- **WHEN** the user runs the calibration routine
- **THEN** the stored alignment is applied to subsequent exports and the
  corrected data matches the bore-defined frame within the stated tolerance
