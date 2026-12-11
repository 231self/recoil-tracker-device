# Tracker sync contract — protocol artifacts

Versioned wire protocol artifacts of the **tracker sync contract**
(`contractVersion` **1**): the normative envelope and canonical label enum
that the tracker firmware emits and the app consumes.

- **Normative spec:**
  [`openspec/changes/add-glock-magazine-baseplate-recoil-tracker/specs/tracker-sync-contract/spec.md`](../openspec/changes/add-glock-magazine-baseplate-recoil-tracker/specs/tracker-sync-contract/spec.md)
- This public repository owns the contract; the apps repository mirrors it
  (`android/app/src/main/java/com/example/tabletopdemo/contract/` in
  `231self/recoil-tracker-apps`). If a mirror and these artifacts disagree,
  this repository wins — fix the mirror, never the contract.

## Contents

| Path | Purpose |
| --- | --- |
| `label-enum.json` | Canonical label enum: canonical wire names, kinds, `labelEnumVersion` |
| `sync-contract.schema.json` | JSON Schema (draft 2020-12) for the envelope and the hash preimage |
| `golden/` | Golden vectors: canonical JSON preimages with pinned SHA-256 `contentHash` values, plus envelope instances that carry them. Envelope instances are the **compact canonical encoding** produced by the firmware's `serializeChunk` (byte-pinned by `firmware/host-tests/contract_golden_test.cpp`); they were regenerated from pretty-printed fixtures when that byte-pin landed — the preimage files and their pinned hashes never changed. |
| `validate.sh` | Parse + hash-recomputation gate (exit 0 = green) |

## Versioning policy

- `contractVersion` is an **integer**, currently **1** (mirrored as
  `ContractVersion` in the apps repo). It is a protocol-level constant, not a
  field on the wire: tracker and app must agree on it before syncing.
- **Breaking changes bump it.** Breaking = any change to the envelope DTO
  shapes (including adding a field: every field is always encoded and unknown
  fields are rejected), the canonical JSON encoding (field order,
  compactness) or its hash inputs, the timestamp semantics, or the units.
- The canonical label enum is versioned separately by `labelEnumVersion`
  (mirrored as `LabelEnumVersion`): bump it whenever a member is added or
  removed or a `canonicalName` changes, so both sides can detect an enum they
  do not share.
- Non-breaking (no bump): documentation, new golden vectors, validation
  tooling.

## Timestamps, epoch, and clock domain

- `SegmentRecord.tStartMs` / `tEndMs` are **milliseconds since session start
  on the tracker's monotonic clock** — not a Unix epoch, not phone wall-clock
  time. `tEndMs >= tStartMs`. Split-time calculations use this tracker clock
  domain only, at millisecond precision.
- At sync the app anchors session start to phone wall-clock time via
  `SessionRecord.phoneClockAnchor`:
  - `offsetMs` — phone wall-clock time (epoch ms) of tracker session start,
    i.e. `phoneNow - trackerElapsedMs`;
  - `driftMsPerMinute` — estimated tracker-clock drift relative to the phone
    clock, in milliseconds per minute.

## Units

| Field | Unit |
| --- | --- |
| `IMUSamples.accel` | m/s² (flat, interleaved `x, y, z` per sample) |
| `IMUSamples.gyro` | rad/s (flat, interleaved `x, y, z` per sample, index-paired with `accel`) |
| `IMUSamples.sampleRateHz` | Hz |
| `tStartMs`, `tEndMs`, `offsetMs` | ms |
| `driftMsPerMinute` | ms/min |

## contentHash

`SyncChunk.contentHash` and `SyncAck.contentHash` are the SHA-256 (lowercase
hex) over the **exact UTF-8 bytes** of the canonical JSON of the chunk's
`segments` array: compact (no whitespace), declaration order, every field
always encoded — the contract encoder's `encodeDefaults = true` semantics,
byte-identical to `contentHashOf(segments)` in the apps mirror.
`recordCount` is `segments.length`; the app echoes both in `SyncAck` so
counts and hashes reconcile at finalize.

The golden vectors in `golden/` pin this pipeline. Their hashes were computed
independently here with `shasum -a 256` and cross-checked against the values
pinned in the apps repo's `SyncContractTest.kt` — both matched
(`4f53cda1…b945` for the empty list, `85962d40…36fa` for the `segment-s0`
fixture).

## Validation

```sh
protocol/validate.sh                          # parse all JSON artifacts, cross-check the label enum, recompute golden hashes
npx --yes ajv-cli validate --spec=draft2020 \
  -s protocol/sync-contract.schema.json -d 'protocol/golden/*.json'   # optional, needs network for first fetch
```

The minimum offline check (schema files parse + golden hashes recompute) is
`validate.sh`, which uses `python3` + `shasum` only and must exit 0. The ajv
run validates the golden envelope instances against the schema; if `npx` is
unavailable, `validate.sh`'s `python3` JSON parse is the documented fallback.
