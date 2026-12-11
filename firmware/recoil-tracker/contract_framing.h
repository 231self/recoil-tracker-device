// Canonical JSON framing for the tracker sync contract (contractVersion 1).
//
// Field names, field order, and units follow protocol/sync-contract.schema.json
// exactly (declaration order, every field always encoded — the Kotlin contract
// encoder's encodeDefaults semantics). Serialization is hand-rolled rather
// than ArduinoJson because contentHash must be byte-identical to the app's
// re-encoding of the same values: key order and number formatting are fixed
// by the contract and cannot be delegated to a generic JSON library.
//
// Number formatting matches Java/Kotlin Float.toString byte-for-byte:
// shortest round-trip decimal, plain notation iff -3 <= exponent <= 6,
// always at least one fractional digit, scientific with 'E' otherwise.
// (protocol/golden/ pins the target; see firmware/host-tests/.)
#ifndef RECOIL_TRACKER_CONTRACT_FRAMING_H
#define RECOIL_TRACKER_CONTRACT_FRAMING_H

#include <stddef.h>
#include <stdint.h>

#include "sha256.h"

namespace contract {

// Wire-protocol version constants (protocol/README.md versioning policy).
constexpr uint32_t kContractVersion = 1;
constexpr uint32_t kLabelEnumVersion = 1;

// Canonical label enum from protocol/label-enum.json (labelEnumVersion 1).
enum class Label : uint8_t {
  Recoil = 0,
  Tremor,
  TriggerPress,
  Rack,
  MagChange,
  Holster,
  Bump,
  Unknown,
};

constexpr size_t kLabelCount = 8;

// Canonical wire name (e.g. Label::TriggerPress -> "trigger-press").
const char* labelWireName(Label label);

// Full-rate IMU samples for one segment, in protocol units:
// accel m/s^2, gyro rad/s, flat interleaved x,y,z per sample.
struct ImuSamples {
  float sampleRateHz;
  const float* accel;  // 3 * sampleCount values
  const float* gyro;   // 3 * sampleCount values, index-paired with accel
  size_t sampleCount;
};

// One labeled segment; tStartMs/tEndMs are ms since session start on the
// tracker monotonic clock (protocol README "Timestamps, epoch, clock domain").
struct SegmentRecord {
  const char* segmentId;
  Label label;
  int32_t tStartMs;
  int32_t tEndMs;
  int32_t algorithmVersion;
  ImuSamples samples;
};

// One chunk of the acknowledged transfer envelope. recordCount is derived
// (== segmentCount) and contentHash is computed by serializeChunk().
struct SyncChunk {
  const char* sessionId;
  int32_t chunkIndex;
  const SegmentRecord* segments;
  size_t segmentCount;
};

// Canonical JSON of the segments array (the contentHash preimage).
// Writes NUL-terminated JSON; returns bytes written (excl. NUL) or -1 if the
// buffer is too small / a value is not finite.
int serializeSegments(const SegmentRecord* segments, size_t count, char* out,
                      size_t cap);

// Full SyncChunk envelope: {"sessionId":...,"chunkIndex":...,"segments":...,
// "recordCount":...,"contentHash":"..."} with contentHash computed over the
// exact serialized segments bytes. Returns bytes written (excl. NUL) or -1.
int serializeChunk(const SyncChunk& chunk, char* out, size_t cap);

// SHA-256 lowercase hex over canonicalSegments[0..len).
void contentHashOf(const char* canonicalSegments, size_t len, char outHex[65]);

// Feeds the canonical JSON of one segment into an existing SHA-256
// context — the session-level record-summary accumulation
// (protocol/gatt-binding.md). Callers add the '[' , ',' and ']' framing
// bytes around the segments themselves; a session with N segments hashes
// exactly the same bytes as serializeSegments() over those N records.
void updateSessionRecordHash(rt::Sha256& ctx,
                             const SegmentRecord& segment);

// Byte form of value as Java/Kotlin Float.toString would encode it.
// Returns false for NaN/Inf or if cap is too small.
bool formatCanonicalFloat(float value, char* out, size_t cap);

}  // namespace contract

#endif  // RECOIL_TRACKER_CONTRACT_FRAMING_H
