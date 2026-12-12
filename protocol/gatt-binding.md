# GATT binding — tracker sync contract v1

Normative BLE binding of the **tracker sync contract** (`contractVersion`
**1**). The device repository owns this text; the apps repository consumes
it and must not fork it (same rule as [`../protocol/README.md`](README.md)).
Protocol JSON payloads are defined by
[`sync-contract.schema.json`](sync-contract.schema.json); this file defines
only the GATT surface.

## Service and characteristic UUIDs

Scheme: `54524bXX-<contractVersion>-4000-8000-54524b53594e`

- `XX` = index `00` for the service, `01`..`05` for its characteristics.
- The **time-mid** (second group) is the contract version as 4 hex digits —
  `0001` for `contractVersion` 1. **A contract bump invalidates
  discovery**: the app recognizes a tracker by the versioned service UUID
  and must re-read the binding after any bump.

| Index | Role | Properties | UUID (contract v1) |
|-------|------|------------|--------------------|
| `00` | service | — | `54524b00-0001-4000-8000-54524b53594e` |
| `01` | identity | READ | `54524b01-0001-4000-8000-54524b53594e` |
| `02` | session | READ | `54524b02-0001-4000-8000-54524b53594e` |
| `03` | record-summary | READ | `54524b03-0001-4000-8000-54524b53594e` |
| `04` | record-data | NOTIFY | `54524b04-0001-4000-8000-54524b53594e` |
| `05` | control | WRITE | `54524b05-0001-4000-8000-54524b53594e` |

## Characteristic payloads

### 01 identity (READ)

UTF-8 JSON:

```json
{"deviceId":"…","model":"…","firmware":"…","algorithmVersion":N,"fifoOverflows":N,"discardedChunks":N,"txStalls":N}
```

- `deviceId` — stable per-device identifier (factory-derived, no secrets).
- `model` — hardware model string.
- `firmware` — firmware version string.
- `algorithmVersion` — the detection-config/algorithm version the firmware
  currently stamps on segments (same provenance field as
  `SegmentRecord.algorithmVersion`).
- `fifoOverflows` — running count of discrete capture data-loss events:
  each event means at least 200 samples (125 ms at 1600 Hz) were produced
  but never delivered (FIFO overrun); drain jitter and buffered backlog do
  not count. Zeroed at session start (including boot), monotonic within a
  session.
- `discardedChunks` — running count of chunks the firmware refused to send
  because serialization failed (e.g. a non-finite sample value); such a
  chunk is discarded whole and never transmitted; monotonic for the boot.
- `txStalls` — running count of record-data fragment sends that stalled
  inside the BLE stack's TX-credit wait or failed and had to be retried;
  monotonic for the boot (send progress itself is observable over serial
  in the heartbeat).

### 02 session (READ only — the app never writes)

UTF-8 JSON:

```json
{"sessionId":"s-…"}
```

The clock anchor (`SessionRecord.phoneClockAnchor`) is recorded app-side at
sync and is not written to the device.

### 03 record-summary (READ)

ASCII, no JSON:

```text
<recordCount>:<contentHash>
```

The device's claimed session totals:

- `recordCount` — number of `SegmentRecord`s produced in the current
  session (segments the device claims, whether or not delivery succeeded).
- `contentHash` — SHA-256 (lowercase hex) over the canonical JSON of the
  session's **full** segments array — the same encoding as a chunk's
  `contentHash` preimage (`[seg0,seg1,…]`, compact, declaration order,
  every field encoded), accumulated across the session. The empty session
  hashes the empty list (`4f53cda1…b945`).

The app reconciles finalize against this claim: its own record count and
recomputed hash must match, or the mismatch is surfaced as a recovery
problem (sync-contract "Finalize reconciliation").

### 04 record-data (NOTIFY)

Contract `SyncChunk` JSON, **fragmented**:

- **First fragment** = ASCII header `#<chunkIndex>|<totalLen>|` immediately
  followed by the first payload bytes of that fragment.
- **Subsequent fragments** = raw continuation bytes of the same chunk.
- The consumer reassembles until `totalLen` bytes of payload have been
  received, then parses the `SyncChunk` JSON and acks it via control.
- Works at the default 23-byte MTU (20-byte payloads) and with negotiated
  MTU (fragments may be larger; the header is always first).
- **Terminal transfer marker** = a chunk with `totalLen` 0 (header only,
  no payload): the device sends `#<chunkIndex>|0|` when the session stops
  after at least one chunk has been transferred, marking end of transfer.
- **Queue-and-send semantics:** the device queues every chunk regardless of
  connection state. Transmission of a queued chunk starts **by itself** once
  a central is connected and record-data is subscribed — no resume command
  is needed to start a queued transfer, and the send offset survives
  disconnects (an in-flight chunk continues on reconnect). `resume` remains
  the app's way to re-send from a given index.

### 05 control (WRITE)

- Acks are contract `SyncAck` JSON:
  `{"sessionId":…,"chunkIndex":N,"recordCount":N,"contentHash":"…","accepted":true|false}`.
- Resume is the binding command:

```json
{"command":"resume","fromIndex":N}
```

  meaning: re-send starting from chunk index `N` (the device re-sends its
  retained in-flight chunk when `fromIndex` matches it).

## Session lifecycle note

Session start/stop observed on the wire is device-local (a session starts
at boot and at device-initiated restart); this binding defines no
app-written session control beyond ack and resume.
