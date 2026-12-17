// Cross-language golden test: the firmware's canonical JSON encoder and
// SHA-256 contentHash must reproduce the pinned values in
// protocol/golden/ (computed independently with shasum and cross-checked
// against the apps repo's SyncContractTest.kt). The SyncChunk envelope is
// byte-pinned against golden/*.chunk.json (compact canonical encoding,
// regenerated from this encoder when the byte-pin landed — preimages are
// unchanged).
//
// Build (from the repo root):
//   g++ -std=c++11 -Wall -Wextra -Werror -Ifirmware/recoil-tracker 
//     firmware/host-tests/contract_golden_test.cpp 
//     firmware/recoil-tracker/contract_framing.cpp 
//     firmware/recoil-tracker/sha256.cpp -o build/contract_golden_test
//   ./build/contract_golden_test [protocol/golden]
// Exit 0 = all checks pass.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>

#include "contract_framing.h"
#include "sample_sanitizer.h"

namespace {

int failures = 0;

void check(bool ok, const char* what, const std::string& detail = "") {
  if (ok) {
    std::printf("PASS %s\n", what);
  } else {
    failures++;
    std::printf("FAIL %s%s%s\n", what, detail.empty() ? "" : ": ",
                detail.c_str());
  }
}

// protocol/golden/segment-s0.list.json — exact bytes, no trailing newline.
const char kGoldenPreimage[] =
    "[{\"segmentId\":\"s0\",\"label\":\"recoil\",\"tStartMs\":1000,"
    "\"tEndMs\":1060,\"algorithmVersion\":3,\"samples\":{\"sampleRateHz\":"
    "1600.0,\"accel\":[0.1,0.2,9.81,-0.3,0.0,9.79],\"gyro\":[0.01,-0.02,"
    "1.5,0.02,-0.01,0.4]}}]";

const char kGoldenSegmentHash[] =
    "85962d4006fe826e266b9a2766cd4c4abb8bddbb7cb854bcf65f24636fc336fa";
const char kGoldenEmptyHash[] =
    "4f53cda18c2baa0c0354bb5f9a3ecbe5ed12ab4d8e11ba873c2f11161202b945";

contract::SegmentRecord makeGoldenSegment() {
  static const float accel[] = {0.1f, 0.2f, 9.81f, -0.3f, 0.0f, 9.79f};
  static const float gyro[] = {0.01f, -0.02f, 1.5f, 0.02f, -0.01f, 0.4f};
  contract::SegmentRecord seg;
  seg.segmentId = "s0";
  seg.label = contract::Label::Recoil;
  seg.tStartMs = 1000;
  seg.tEndMs = 1060;
  seg.algorithmVersion = 3;
  seg.samples.sampleRateHz = 1600.0f;
  seg.samples.accel = accel;
  seg.samples.gyro = gyro;
  seg.samples.sampleCount = 2;
  return seg;
}

void testFloatFormatting() {
  struct Case {
    float value;
    const char* expected;  // Java Float.toString byte form
  };
  // Verified against jshell: Float.toString / Double.toString output.
  static const Case kCases[] = {
      {1600.0f, "1600.0"},   {0.1f, "0.1"},         {9.81f, "9.81"},
      {-0.3f, "-0.3"},       {0.0f, "0.0"},         {-0.0f, "-0.0"},
      {9.79f, "9.79"},       {0.01f, "0.01"},       {-0.02f, "-0.02"},
      {1.5f, "1.5"},         {0.02f, "0.02"},       {-0.01f, "-0.01"},
      {0.4f, "0.4"},         {1.0E7f, "1.0E7"},     {9.9E-4f, "9.9E-4"},
      {0.001f, "0.001"},     {1.6E-5f, "1.6E-5"},   {1000000.0f, "1000000.0"},
      {8388609.0f, "8388609.0"}, {1.0E7f, "1.0E7"}, {-39.25f, "-39.25"},
      {2.5E-4f, "2.5E-4"},   {0.00099f, "9.9E-4"},
  };
  for (const Case& c : kCases) {
    char buf[48];
    bool ok = contract::formatCanonicalFloat(c.value, buf, sizeof buf);
    std::string detail =
        std::string(ok ? buf : "<error>") + " != " + c.expected;
    check(ok && strcmp(buf, c.expected) == 0, "formatCanonicalFloat",
          detail);
  }
  char buf[8];
  check(!contract::formatCanonicalFloat(0.0f / 0.0f, buf, sizeof buf),
        "formatCanonicalFloat rejects NaN");
}

void testGoldenPreimage(const char* goldenDir) {
  contract::SegmentRecord seg = makeGoldenSegment();
  char out[4096];
  int len = contract::serializeSegments(&seg, 1, out, sizeof out);
  check(len == int(strlen(kGoldenPreimage)) &&
            strcmp(out, kGoldenPreimage) == 0,
        "serializeSegments == protocol/golden/segment-s0.list.json bytes",
        len < 0 ? std::string("serialize failed") : std::string(out));

  if (len > 0) {
    char hash[65];
    contract::contentHashOf(out, size_t(len), hash);
    check(strcmp(hash, kGoldenSegmentHash) == 0, "segment-s0 contentHash",
          hash);
  }

  // Byte-compare against the golden file itself when a path is given.
  if (goldenDir) {
    std::string path = std::string(goldenDir) + "/segment-s0.list.json";
    std::ifstream f(path, std::ios::binary);
    std::stringstream ss;
    ss << f.rdbuf();
    std::string fileBytes = ss.str();
    check(fileBytes == kGoldenPreimage, "golden file bytes == embedded copy",
          path);
  }
}

void testEmptyList() {
  char out[8];
  int len = contract::serializeSegments(nullptr, 0, out, sizeof out);
  check(len == 2 && strcmp(out, "[]") == 0, "empty segments preimage",
        out);
  char hash[65];
  contract::contentHashOf(out, size_t(len), hash);
  check(strcmp(hash, kGoldenEmptyHash) == 0, "empty-list contentHash", hash);
}

std::string readFileBytes(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

void testChunkEnvelope() {
  contract::SegmentRecord seg = makeGoldenSegment();
  contract::SyncChunk chunk;
  chunk.sessionId = "sess-abc";
  chunk.chunkIndex = 0;
  chunk.segments = &seg;
  chunk.segmentCount = 1;

  char out[4096];
  int len = contract::serializeChunk(chunk, out, sizeof out);
  check(len > 0, "serializeChunk succeeds", len < 0 ? "overflow" : "");
  if (len <= 0) return;

  static const char kPrefix[] =
      "{\"sessionId\":\"sess-abc\",\"chunkIndex\":0,\"segments\":[";
  check(strncmp(out, kPrefix, strlen(kPrefix)) == 0,
        "chunk envelope field order (sessionId,chunkIndex,segments)", out);
  check(strstr(out, "\"recordCount\":1") != nullptr, "chunk recordCount");
  std::string needle =
      std::string("\"contentHash\":\"") + kGoldenSegmentHash + "\"";
  check(strstr(out, needle.c_str()) != nullptr, "chunk contentHash field",
        out);
  // Envelope must end with the hash field (declaration order).
  static const char kSuffix[] = "\"}";
  check(len >= 2 && strcmp(out + len - 2, kSuffix) == 0, "chunk suffix");

  // Overflow behavior: a too-small buffer must fail, not truncate.
  char small[64];
  check(contract::serializeChunk(chunk, small, sizeof small) == -1,
        "serializeChunk rejects undersized buffer");
  // Undersized cap smaller than the prefix must fail cleanly (size_t
  // underflow guard).
  char tiny[8];
  check(contract::serializeChunk(chunk, tiny, sizeof tiny) == -1,
        "serializeChunk rejects cap <= prefix length");
}

// Byte-pin: firmware serializeChunk output must equal the golden chunk
// envelope files byte-for-byte (not just their embedded hashes).
void testChunkFileBytes(const char* goldenDir) {
  if (!goldenDir) {
    std::printf("SKIP chunk file byte-pin (no golden dir given)\n");
    return;
  }

  contract::SegmentRecord seg = makeGoldenSegment();
  contract::SyncChunk chunk;
  chunk.sessionId = "sess-abc";
  chunk.chunkIndex = 0;
  chunk.segments = &seg;
  chunk.segmentCount = 1;
  char out[4096];
  int len = contract::serializeChunk(chunk, out, sizeof out);
  check(len > 0, "byte-pin: serializeChunk(segment) succeeds");
  if (len > 0) {
    std::string fileBytes =
        readFileBytes(std::string(goldenDir) + "/segment-s0.chunk.json");
    check(fileBytes == std::string(out, size_t(len)),
          "byte-pin: serializeChunk == protocol/golden/segment-s0.chunk.json",
          fileBytes.size() == size_t(len) ? std::string("bytes differ")
                                          : std::string("length differs"));
  }

  contract::SyncChunk emptyChunk;
  emptyChunk.sessionId = "sess-empty";
  emptyChunk.chunkIndex = 0;
  emptyChunk.segments = nullptr;
  emptyChunk.segmentCount = 0;
  len = contract::serializeChunk(emptyChunk, out, sizeof out);
  check(len > 0, "byte-pin: serializeChunk(empty) succeeds");
  if (len > 0) {
    std::string fileBytes =
        readFileBytes(std::string(goldenDir) + "/empty.chunk.json");
    check(fileBytes == std::string(out, size_t(len)),
          "byte-pin: serializeChunk == protocol/golden/empty.chunk.json",
          fileBytes.size() == size_t(len) ? std::string("bytes differ")
                                          : std::string("length differs"));
  }
}

}  // namespace

// The record-summary claim hashes the session's segments array exactly
// like a chunk preimage: for a one-segment session it must equal the pinned
// golden hash (protocol/gatt-binding.md record-summary semantics).
void testSessionRecordHash() {
  contract::SegmentRecord seg = makeGoldenSegment();
  rt::Sha256 ctx;
  ctx.init();
  ctx.update(reinterpret_cast<const uint8_t*>("["), 1);
  contract::updateSessionRecordHash(ctx, seg);
  ctx.update(reinterpret_cast<const uint8_t*>("]"), 1);
  char hex[65];
  rt::sha256HexFinal(ctx, hex);
  check(strcmp(hex, kGoldenSegmentHash) == 0,
        "record-summary session hash == golden contentHash (1 segment)", hex);
}

// Live-bug regression: a non-finite sample value must make the WHOLE
// serialization fail (the caller discards the chunk) and the partial
// buffer must never contain an empty slot (",,").
void testNonFiniteChunkDiscarded() {
  static float accel[] = {0.1f, 0.2f, 9.81f, NAN, 0.0f, 9.79f};
  static const float gyro[] = {0.01f, -0.02f, 1.5f, 0.02f, -0.01f, 0.4f};
  contract::SegmentRecord seg = makeGoldenSegment();
  seg.samples.accel = accel;
  seg.samples.gyro = gyro;

  static char out[4096];
  memset(out, 0, sizeof out);
  int len = contract::serializeSegments(&seg, 1, out, sizeof out);
  check(len == -1, "non-finite accel -> serializeSegments returns failure");
  check(strstr(out, ",,") == nullptr,
        "failed buffer never contains an empty slot (',,')", out);

  static const float accelOk[] = {0.1f, 0.2f, 9.81f, -0.3f, 0.0f, 9.79f};
  static float gyroInf[] = {0.01f, -0.02f, INFINITY, 0.02f, -0.01f, 0.4f};
  seg.samples.accel = accelOk;
  seg.samples.gyro = gyroInf;
  contract::SyncChunk chunk;
  chunk.sessionId = "sess-abc";
  chunk.chunkIndex = 0;
  chunk.segments = &seg;
  chunk.segmentCount = 1;
  memset(out, 0, sizeof out);
  len = contract::serializeChunk(chunk, out, sizeof out);
  check(len == -1, "Inf gyro -> serializeChunk DISCARDED (returns failure)");
  check(strstr(out, ",,") == nullptr,
        "discarded chunk buffer never contains an empty slot", out);

  // sampleRateHz garbage must fail the chunk the same way.
  seg.samples.gyro = gyro;
  seg.samples.sampleRateHz = NAN;
  memset(out, 0, sizeof out);
  len = contract::serializeChunk(chunk, out, sizeof out);
  check(len == -1, "non-finite sampleRateHz -> serializeChunk discarded");
}

// Live-bug regression: sanitize at the capture boundary — reject
// non-finite, clamp out-of-range, leave in-range samples untouched.
void testSanitizeSample() {
  capture::SanitizeLimits limits;

  float a[3] = {1.0f, NAN, 3.0f};
  float g[3] = {0.0f, 0.0f, 0.0f};
  check(!capture::sanitizeSample(a, g, limits, nullptr),
        "sanitize rejects NaN component");

  a[1] = 1.0f;
  g[2] = INFINITY;
  check(!capture::sanitizeSample(a, g, limits, nullptr),
        "sanitize rejects Inf component");

  uint8_t sat = 0;
  a[0] = 200.0f;
  a[1] = -200.0f;
  a[2] = 5.0f;
  g[0] = 0.0f;
  g[1] = 1000.0f;
  g[2] = -0.5f;
  check(capture::sanitizeSample(a, g, limits, &sat),
        "finite out-of-range sample accepted after clamp");
  check(a[0] == limits.accelMps2 && a[1] == -limits.accelMps2,
        "accel clamped to configured range");
  check(a[2] == 5.0f, "in-range accel component untouched");
  check(g[1] == limits.gyroRadS, "gyro clamped to configured range");
  check((sat & capture::kSatAccelX) && (sat & capture::kSatAccelY) &&
            (sat & capture::kSatGyroY),
        "clamped components set sat flags");

  float a2[3] = {0.1f, -9.8f, 38.0f};
  float g2[3] = {0.01f, -33.0f, 0.0f};
  float a2copy[3];
  float g2copy[3];
  memcpy(a2copy, a2, sizeof a2);
  memcpy(g2copy, g2, sizeof g2);
  sat = 0;
  check(capture::sanitizeSample(a2, g2, limits, &sat),
        "in-range sample accepted");
  check(memcmp(a2, a2copy, sizeof a2) == 0 &&
            memcmp(g2, g2copy, sizeof g2) == 0 && sat == 0,
        "in-range sample bitwise untouched, no flags");
}

// Regression: the timestamp grid stays monotonic through reordering
// (segmentation's unsigned gap check depends on this — see imu_capture).
void testStampGridMonotonic() {
  capture::StampGrid grid;
  check(grid.stamp(100) == 100, "first stamp passes through");
  check(grid.stamp(50) == 100, "backward stamp clamped to previous");
  check(grid.stamp(101) == 101, "in-order stamp passes through");
  check(grid.stamp(110) == 110, "forward stamp passes through");
}

// Regression: fifoOverflows semantics — discrete data-loss events only.
// Drain jitter/backlog (samples delayed but delivered) must never count;
// samples produced but never delivered count once per threshold quantum;
// reset() zeroes the counter (session start / boot).
void testLossDetector() {
  const uint32_t kThreshold = 200;  // firmware value: 125 ms at 1600 Hz

  // Healthy timeline: sample i stamped at ms = i*5/8 -> 1600 Hz exactly,
  // deficit stays below 1 -> zero events.
  capture::LossDetector healthy;
  for (uint32_t i = 0; i < 10000; i++) {
    healthy.observe((i * 5u) / 8u, kThreshold);
  }
  check(healthy.events == 0, "healthy 1600 Hz stream -> 0 loss events",
        std::to_string(healthy.events));

  // Drain stall WITH full backlog delivery: 1000 samples, then a 60 ms
  // stall, then all 96 backlog samples delivered with drain-anchored
  // stamps (jump together). Deficit peaks ~96 < 200 -> zero events.
  capture::LossDetector stalled;
  for (uint32_t i = 0; i < 1000; i++) {
    stalled.observe((i * 5u) / 8u, kThreshold);
  }
  uint32_t stallStamp = (999u * 5u) / 8u + 60u;
  for (uint32_t i = 0; i < 96; i++) {
    stalled.observe(stallStamp, kThreshold);
  }
  check(stalled.events == 0,
        "stall with full backlog delivered -> 0 loss events",
        std::to_string(stalled.events));

  // Real loss: 300 samples produced during a stall but NEVER delivered
  // (FIFO overwrite); timeline jumps by 300/1.6 = 187 ms. First delivered
  // sample after the stall sees deficit >= 200 -> exactly one event,
  // then the baseline resyncs (no double counting).
  capture::LossDetector lost;
  for (uint32_t i = 0; i < 1000; i++) {
    lost.observe((i * 5u) / 8u, kThreshold);
  }
  uint32_t lossStamp = (999u * 5u) / 8u + 187u;
  lost.observe(lossStamp, kThreshold);
  check(lost.events == 1, "300 samples never delivered -> exactly 1 event",
        std::to_string(lost.events));
  // Continue on the healthy timeline from the resync point: no more events.
  for (uint32_t i = 0; i < 5000; i++) {
    lost.observe(lossStamp + (i * 5u) / 8u, kThreshold);
  }
  check(lost.events == 1, "resync prevents double counting",
        std::to_string(lost.events));

  lost.reset();
  check(lost.events == 0 && !lost.anchored,
        "reset() zeroes the counter (session start / boot)");
}

// Regression: the capture-drain throughput root cause (gap P0-3) is a
// SUSTAINED rate deficit, not a single stall. At the bench-measured
// ~280 samples/s (one 8-sample watermark batch per ~28.6 ms loop pass)
// while stamps keep advancing with wall time, the deficit grows
// (1600 - 280) = 1320 samples/s and fires a 200-sample loss quantum
// ~6.6 times/s — 32 events per 5 s heartbeat window, matching the
// pre-fix bench (~25-30 per 5 s). The bulk-drain fix must instead look
// like the healthy 1600 Hz timeline (zero events).
void testLossDetectorSustainedDeficit() {
  const uint32_t kThreshold = 200;  // firmware value: 125 ms at 1600 Hz

  // Pre-fix throughput: 1400 delivered samples per 5 s (280/s), stamped
  // on the wall-clock timeline (drain-anchored) -> 32 discrete events.
  capture::LossDetector slow;
  for (uint32_t i = 0; i < 1400; i++) {
    slow.observe(uint32_t(uint64_t(i) * 1000u / 280u), kThreshold);
  }
  check(slow.events == 32, "sustained 280/s -> 32 events per 5 s",
        std::to_string(slow.events));

  // Fixed throughput: the full 8000 samples of the same 5 s window ->
  // deficit never reaches one quantum -> zero events.
  capture::LossDetector fixed;
  for (uint32_t i = 0; i < 8000; i++) {
    fixed.observe((i * 5u) / 8u, kThreshold);
  }
  check(fixed.events == 0, "sustained 1600/s -> 0 events per 5 s",
        std::to_string(fixed.events));
}

int main(int argc, char** argv) {
  const char* goldenDir = argc > 1 ? argv[1] : nullptr;

  testFloatFormatting();
  testGoldenPreimage(goldenDir);
  testEmptyList();
  testChunkEnvelope();
  testChunkFileBytes(goldenDir);
  testSessionRecordHash();
  testNonFiniteChunkDiscarded();
  testSanitizeSample();
  testStampGridMonotonic();
  testLossDetector();
  testLossDetectorSustainedDeficit();

  if (failures == 0) {
    std::printf("GOLDEN_CROSSCHECK_OK %s\n", kGoldenSegmentHash);
    return 0;
  }
  std::printf("GOLDEN_CROSSCHECK_FAIL %d failure(s)\n", failures);
  return 1;
}
