# Tracker sync contract

## Purpose

Pin the single normative contract between the tracker and the app — session
identity, transfer envelope, timestamps, labels, provenance, and
reconciliation — so the integration is implementable and measurements are
reproducible. This contract is owned by the **public device repository**
alongside the firmware that emits it and is versioned there; the **private
apps repository** consumes it as a dependency and must not fork it.

## ADDED Requirements

### Requirement: Session identity and transfer envelope

The tracker SHALL identify each capture session with a unique session id and
transfer records in a chunked envelope with per-chunk acknowledgements,
integrity checks (record counts and a content hash), and resumable transfer
after a disconnect.

#### Scenario: Resume after disconnect

- **WHEN** the link drops mid-transfer
- **THEN** transfer resumes and every record arrives exactly once, with no
  loss and no duplication

#### Scenario: Finalize reconciliation

- **WHEN** the app finalizes a session
- **THEN** record counts and hashes match between tracker and app, or the
  mismatch is surfaced as a recovery problem

### Requirement: Timestamps and clock alignment

Segment timestamps SHALL be in milliseconds since session start on the
tracker's monotonic clock. At sync the app SHALL anchor session start to
phone wall-clock time and record the offset and drift estimate. Split-time
calculations SHALL use the tracker clock domain only.

#### Scenario: Split precision

- **WHEN** two shots land 150 ms apart
- **THEN** the split is computed within the tracker clock domain and
  reported to millisecond precision

### Requirement: Canonical label enum

Records SHALL use one canonical label enum: `recoil`, `non-recoil`
(tremor, trigger-press, rack, mag-change, holster, bump), or `unknown`.
The enum SHALL be versioned, and both sides SHALL interpret it identically.
`unknown` is neither a recoil event nor a non-recoil class.

#### Scenario: Enum consistency

- **WHEN** firmware and app exchange records
- **THEN** every label maps to the same enum value on both sides

### Requirement: Provenance stamps

Each transferred segment SHALL carry the detection-config/algorithm version
that produced its label and its full-rate samples. Every derived row the app
computes SHALL reference the algorithm version of its inputs.

#### Scenario: Reprocessing lineage

- **WHEN** thresholds change and a session is reprocessed
- **THEN** old and new derived rows are distinguishable by algorithm
  version, and the raw record that produced them is unchanged

### Requirement: Lossless sync

Sync SHALL be lossless across disconnects and multi-hour sessions. The
tracker SHALL buffer records until acknowledged, and both live streaming and
post-session bulk sync SHALL be supported modes.

#### Scenario: Long session bulk sync

- **WHEN** a multi-hour session is synced after the fact
- **THEN** the app receives every record exactly once
