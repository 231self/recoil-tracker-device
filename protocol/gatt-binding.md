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
- `discardedChunks` — running count of segments the firmware refused to
  retain: serialization failed (e.g. a non-finite sample value, discarded
  whole) or the bounded chunk queue was full. A discarded segment is never
  transmitted and never added to the record-summary claim; monotonic for
  the boot. The app SHALL re-read identity after `session-stop` and treat
  any increase since session start as data loss (needs recovery), never as
  a complete session.
- `fifoOverflows` resets at `session-start`; the app SHALL compare its
  stop-time value with the start-time baseline and treat an increase as
  data loss (needs recovery).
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

- `recordCount` — number of `SegmentRecord`s committed to the current
  session's bounded chunk queue (successfully serialized and retained for
  delivery). A segment dropped because the queue is full or its
  serialization failed is **not** claimed; the firmware counts it in its
  heartbeat diagnostics instead.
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
  MTU (**fragments up to `MTU − 3`, max 244 bytes**; the header is always
  first; a fixed 20-byte fragment assumption is invalid).
- **Terminal transfer marker** = a chunk with `totalLen` 0 (header only,
  no payload): the device sends `#<chunkIndex>|0|` with the next chunk
  index after every queued chunk has been transmitted and acked when the
  session stops with at least one queued chunk, marking end of transfer.
  An empty session sends no terminal marker.
- **Queue-and-send semantics:** the device keeps a **bounded queue** of
  serialized chunks awaiting ack regardless of connection state (no
  overwrite / no spill). Transmission of the queue head starts **by
  itself** once a central is connected and record-data is subscribed — no
  resume command is needed to start or continue a queued transfer, and the
  send offset survives disconnects. Each accepted ack removes the head and
  the next queued chunk starts immediately. When the queue is full a new
  segment is dropped **before** entering the record-summary claim and is
  counted in firmware diagnostics (`segDropped` and the boot-monotonic
  identity `discardedChunks`) and never reported as a complete session.
  When the queue is full the firmware keeps the queue head offered to the
  pump so it drains as soon as a subscribed central is available; `resume`
  re-sends the queue head from its index.

### 05 control (WRITE)

- Acks are contract `SyncAck` JSON:
  `{"sessionId":…,"chunkIndex":N,"recordCount":N,"contentHash":"…","accepted":true|false}`.
- Resume is the binding command:

```json
{"command":"resume","fromIndex":N}
```

  meaning: re-send starting from chunk index `N` (the device re-sends its
  retained queue head when `fromIndex` matches it).

- Session control commands are binding commands written by the app:

```json
{"command":"session-start"}
{"command":"session-stop"}
```

  **`session-start`** starts a new capture session on the tracker: it
  assigns a new session id, zeroes the session's record claim (summary
  `0:<empty-list hash>`), resets segment ids and cancels any stale queued
  send. The app SHALL write it before a new tracking session, then re-read
  the session and record-summary characteristics before starting the
  transfer; the values read before the start belong to the previous
  session and MUST NOT be used for the new one.

  **`session-stop`** ends the active session: no further segments are
  produced. The tracker drains **every queued chunk** (the app acks each
  one, releasing the next) and then sends the terminal transfer marker
  (`#<chunkIndex>|0|`) with the next chunk index when at least one chunk was
  queued in the session; a session with no queued chunks sends no terminal
  marker. The app SHALL wait for the terminal marker (or observe the final
  record-summary claim when the session is empty), re-read record-summary,
  and reconcile before finalizing.

## Session lifecycle note

Session start/stop is app-controlled through the control characteristic
commands above. A boot (or device-initiated restart) begins a session so
the tracker can be advertised and bench-tested without a central; the app
starts its own session with `session-start` and ends it with
`session-stop`. The record-data terminal marker belongs to that explicit
stop, so a session is only complete after its terminal has been received
and acked (or its final claim confirms an empty transfer).
