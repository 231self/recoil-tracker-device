// Recoil tracker firmware — Nano 33 BLE Sense Rev2 (nRF52840 + BMI270).
//
// Capture: 1600 Hz accel+gyro FIFO (imu_capture), drained into a ring
// buffer of raw SI samples (m/s^2, rad/s) per protocol/README.md.
// Segmentation: onset-detection stub producing recoil/unknown
// SegmentRecords (segmentation.h — tuning is OpenSpec task 2.2).
// Framing: SegmentRecord/SyncChunk canonical JSON + SHA-256 contentHash
// (contract_framing), byte-compatible with protocol/golden/.
// BLE: GATT service streaming SyncChunk JSON (ble_service), UUIDs in
// firmware/README.md.
//
// Build: arduino-cli compile --fqbn arduino:mbed_nano:nano33ble \
//           firmware/recoil-tracker
#include <Arduino.h>

#include "ble_service.h"
#include "contract_framing.h"
#include "imu_capture.h"
#include "segmentation.h"

static const char kFirmwareVersion[] = "0.2.0-dev";

static ImuCapture imuCapture;
static ble::Service bleService;
static capture::Segmenter segmenter;

// Session lifecycle: monotonic ms since session start is the contract
// timestamp domain (protocol README "Timestamps, epoch, clock domain").
static char sessionId[32];
static uint32_t sessionStartMs = 0;
static bool sessionActive = false;
static uint32_t chunkSeq = 0;        // next chunk index to build
static uint32_t droppedSegments = 0;  // completed but blocked by an unacked chunk

// In-flight chunk: serialized once, buffered until the app acks it
// (SyncAck), so transfer resumes exactly once after a disconnect.
static char chunkBuf[32768];
static size_t chunkBufLen = 0;  // exact serialized length (never strlen)
static bool chunkInFlight = false;
static uint32_t chunkInFlightIndex = 0;
static bool anyChunkSent = false;      // any chunk sent this session
static bool terminalMarkerPending = false;  // queued once the send drains
static uint32_t discardedChunks = 0;     // failed serialization -> identity
static uint32_t nonFiniteDroppedAtBoundary = 0;  // belt at ring->segmenter

// Session record claim (protocol/gatt-binding.md record-summary):
// recordCount + SHA-256 over the session's full canonical segments array.
static rt::Sha256 sessionHash;
static uint32_t sessionRecordCount = 0;
static const char kEmptyListHash[] =
    "4f53cda18c2baa0c0354bb5f9a3ecbe5ed12ab4d8e11ba873c2f11161202b945";

static void notifyOrLogChunk(const char* json, size_t len, uint32_t index) {
  // Queue UNCONDITIONALLY (bug fix): readiness (connected + subscribed)
  // is evaluated by pumpTx() every loop pass, so a chunk built while no
  // central is present starts transmitting by itself once a central
  // connects and subscribes — gating the queue on connection here is what
  // made the sender dead for chunks built offline.
  bleService.queueChunk(json, len, index);
  Serial.print("chunk queued index=");
  Serial.print(index);
  Serial.print(" bytes=");
  Serial.println(len);
}

static void startSession() {
  sessionStartMs = millis();
  sessionActive = true;
  chunkSeq = 0;
  chunkInFlight = false;
  bleService.cancelTx();  // never let a stale queued send survive a restart
  capture::SegmenterConfig segConfig;
  segmenter.reset(segConfig);

  // Session record claim restarts with the session.
  sessionHash.init();
  sessionHash.update(reinterpret_cast<const uint8_t*>("["), 1);
  sessionRecordCount = 0;
  anyChunkSent = false;
  bleService.setRecordSummary(0, kEmptyListHash);

  // Session id: session-start ms + a 64-bit suffix mixed from BOTH nRF52840
  // FICR DEVICEID words (factory-random, per-device) and micros() (per
  // boot) — >= 48 random bits, unique across reboots without an RTC.
  uint32_t d0 = *reinterpret_cast<volatile uint32_t*>(0x10000060UL);
  uint32_t d1 = *reinterpret_cast<volatile uint32_t*>(0x10000064UL);
  uint64_t mix = (uint64_t(d0) << 32) | uint64_t(d1);
  mix ^= uint64_t(micros()) + 0x9E3779B97F4A7C15ULL;
  mix = (mix ^ (mix >> 30)) * 0xBF58476D1CE4E5B9ULL;  // splitmix64 finalizer
  mix = (mix ^ (mix >> 27)) * 0x94D049BB133111EBULL;
  mix ^= mix >> 31;
  snprintf(sessionId, sizeof sessionId, "s-%08lx-%016llx",
           (unsigned long)sessionStartMs, (unsigned long long)mix);
  bleService.setSessionId(sessionId);
  imuCapture.begin(sessionStartMs);
  Serial.print("session start ");
  Serial.println(sessionId);
}

static void stopSession() {
  sessionActive = false;
  // Terminal transfer marker: a chunk with totalLen 0 (gatt-binding.md),
  // sent after at least one chunk has been transferred.
  if (anyChunkSent) {
    if (bleService.txActive()) {
      terminalMarkerPending = true;  // marker follows the last fragment
    } else {
      notifyOrLogChunk("", 0, chunkSeq);
    }
    anyChunkSent = false;
  }
  Serial.println("session stop");
}

// Adds a completed segment to the session record claim (record-summary).
static void recordSegment(const contract::SegmentRecord& seg) {
  if (sessionRecordCount > 0) {
    sessionHash.update(reinterpret_cast<const uint8_t*>(","), 1);
  }
  contract::updateSessionRecordHash(sessionHash, seg);
  sessionRecordCount++;
  // Current claim = hash of the complete array so far; finalize a copy.
  rt::Sha256 withBracket = sessionHash;
  withBracket.update(reinterpret_cast<const uint8_t*>("]"), 1);
  char hex[65];
  rt::sha256HexFinal(withBracket, hex);
  bleService.setRecordSummary(sessionRecordCount, hex);
}

// Serialize + hash one segment as a single-record chunk and hand it to the
// BLE layer; stays in flight until the app acks it.
static void emitSegment(const contract::SegmentRecord& seg) {
  if (chunkInFlight) {
    // Skeleton flow control: one unacked chunk at a time. Full record
    // buffering until ack (multi-hour lossless sync) is OpenSpec task 2.4.
    droppedSegments++;
    Serial.println("segment dropped (chunk in flight)");
    return;
  }
  contract::SyncChunk chunk;
  chunk.sessionId = sessionId;
  chunk.chunkIndex = int32_t(chunkSeq);
  chunk.segments = &seg;
  chunk.segmentCount = 1;

  int len = contract::serializeChunk(chunk, chunkBuf, sizeof chunkBuf);
  if (len < 0) {
    // Fail closed: serialization aborted (non-finite value, buffer
    // overflow) — discard the WHOLE chunk, never notify/log partial JSON.
    discardedChunks++;
    Serial.println("chunk discarded (serialize failed)");
    return;
  }
  chunkBufLen = size_t(len);
  chunkInFlight = true;
  chunkInFlightIndex = chunkSeq;
  anyChunkSent = true;
  notifyOrLogChunk(chunkBuf, chunkBufLen, chunkInFlightIndex);
}

// Empty-chunk contract self-check: SHA-256 of the canonical empty segments
// array must equal the pinned golden hash (protocol/golden/empty-list.json).
static bool runEmptyListSelfCheck() {
  char preimage[8];
  int len = contract::serializeSegments(nullptr, 0, preimage, sizeof preimage);
  if (len < 0) return false;
  char hash[65];
  contract::contentHashOf(preimage, size_t(len), hash);
  static const char kExpected[] =
      "4f53cda18c2baa0c0354bb5f9a3ecbe5ed12ab4d8e11ba873c2f11161202b945";
  bool ok = strcmp(hash, kExpected) == 0;
  Serial.print(ok ? "SELF_CHECK_OK empty-list " : "SELF_CHECK_FAIL empty-list ");
  Serial.println(hash);
  return ok;
}

void setup() {
  Serial.begin(115200);
  Serial.print("recoil-tracker firmware ");
  Serial.print(kFirmwareVersion);
  Serial.print(" contract ");
  Serial.println(contract::kContractVersion);

  runEmptyListSelfCheck();

  startSession();

  if (!bleService.begin(kFirmwareVersion, sessionId,
                        capture::SegmenterConfig().algorithmVersion)) {
    Serial.println("BLE init failed");
  } else {
    Serial.print("BLE advertising as ");
    Serial.println(ble::kDeviceLocalName);
  }
}

void loop() {
  static uint32_t loopPasses = 0;  // heartbeat pass-cadence counter
  loopPasses++;
  bleService.poll();

  ble::ControlCommand cmd;
  if (bleService.takeCommand(cmd)) {
    using Type = ble::ControlCommand::Type;
    switch (cmd.type) {
      case Type::Ack:
        // accepted → chunk delivered exactly once; advance. Rejected →
        // keep the chunk in flight and re-send it (resumable).
        if (chunkInFlight && cmd.chunkIndex == int32_t(chunkInFlightIndex)) {
          if (cmd.accepted) {
            chunkInFlight = false;
            chunkSeq++;
            Serial.print("ack chunk ");
            Serial.println(chunkInFlightIndex);
          } else {
            Serial.print("nack chunk, resent ");
            Serial.println(chunkInFlightIndex);
            notifyOrLogChunk(chunkBuf, chunkBufLen, chunkInFlightIndex);
          }
        }
        break;
      case Type::Resume:
        // Resume-from-index: re-send the retained in-flight chunk when the
        // app asks for it (chunks already acked are gone in this skeleton).
        if (chunkInFlight && cmd.fromIndex == int32_t(chunkInFlightIndex)) {
          notifyOrLogChunk(chunkBuf, chunkBufLen, chunkInFlightIndex);
          Serial.print("resume resent chunk ");
          Serial.println(chunkInFlightIndex);
        } else {
          Serial.print("resume ignored from index ");
          Serial.println(cmd.fromIndex);
        }
        break;
      case Type::SessionStart:
        startSession();
        break;
      case Type::SessionStop:
        stopSession();
        break;
      default:
        break;
    }
  }

  // Transmit at most one record-data fragment this pass (resumes where it
  // left off — no resume command needed mid-send).
  bleService.pumpTx();
  if (terminalMarkerPending && !bleService.txActive()) {
    terminalMarkerPending = false;
    notifyOrLogChunk("", 0, chunkSeq);
  }

  // Capture -> ring buffer -> segmenter -> chunk framing.
  imuCapture.poll();
  ImuCapture::Sample sample;
  static uint32_t rateAccum = 0;  // samples drained since last heartbeat
  static const capture::SanitizeLimits kBoundaryLimits;
  while (imuCapture.pop(sample)) {
    rateAccum++;
    if (!sessionActive) continue;
    // Belt at the ring -> segmenter boundary: a sample with non-finite
    // components never reaches segmentation or framing (imu_capture
    // already sanitizes at the ring write; this catches corruption in
    // between). In-range samples pass through untouched.
    if (!capture::sanitizeSample(sample.accelMps2, sample.gyroRadS,
                                 kBoundaryLimits, nullptr)) {
      nonFiniteDroppedAtBoundary++;
      continue;
    }
    contract::SegmentRecord seg;
    if (segmenter.push(sample, seg)) {
      recordSegment(seg);  // claimed regardless of delivery (see README)
      emitSegment(seg);
    }
  }

  static uint32_t lastHeartbeatMs = 0;
  uint32_t now = millis();
  if (now - lastHeartbeatMs >= 5000) {
    lastHeartbeatMs = now;
    Serial.print("heartbeat session=");
    Serial.print(sessionId);
    Serial.print(" active=");
    Serial.print(sessionActive ? 1 : 0);
    Serial.print(" rate=");
    Serial.print(rateAccum);  // samples drained since last heartbeat
    Serial.print(" ring=");
    Serial.print(imuCapture.available());
    Serial.print(" dropped=");
    Serial.print(imuCapture.droppedSamples());
    Serial.print(" saturated=");
    Serial.print(imuCapture.saturatedSamples());
    Serial.print(" segments=");
    Serial.print(segmenter.segmentsEmitted());
    Serial.print(" trigger=");
    Serial.print(segmenter.lastTriggerName());  // axis|yaw|pitch|none
    Serial.print(" segDropped=");
    Serial.print(droppedSegments);
    Serial.print(" chunk=");
    Serial.print(chunkInFlight ? "inflight" : "idle");
    Serial.print(" fifoOverflows=");
    Serial.print(imuCapture.fifoOverflows());
    Serial.print(" nonFinite=");
    Serial.print(imuCapture.nonFiniteDropped() + nonFiniteDroppedAtBoundary);
    Serial.print(" discChunks=");
    Serial.print(discardedChunks);
    Serial.print(" tx=");
    Serial.print(bleService.txState());  // readiness reason, one line
    Serial.print("/");
    Serial.print(bleService.txFragmentsSent());
    Serial.print("/");
    Serial.print(bleService.txBytesSent());
    Serial.print(" txAttempts=");
    Serial.print(bleService.txAttempts());
    Serial.print(" txStalls=");
    Serial.print(bleService.txStalls());
    // Drain-path observability (round 3): which path loaded batches since
    // the last heartbeat, how long the last load took and where that
    // time went (batchUs=<read>/<ext>: phase 1 = bmi2_read_fifo_data's
    // I2C read + config read + 450 µs APS delay, phase 2 = extractors +
    // pairing; NO arrival wait exists in the load — a read-dominated
    // split localizes any overrun to the transport), loop cadence (pass
    // period = 5000/pass ms), and the boot pin-gate state.
    static uint32_t prevFastLoads = 0;
    static uint32_t prevFbLoads = 0;
    static uint32_t prevFailLoads = 0;
    static uint32_t prevLoopPasses = 0;
    Serial.print(" drain=");
    Serial.print(imuCapture.fastBatchLoads() - prevFastLoads);
    Serial.print("/");
    Serial.print(imuCapture.fallbackLoads() - prevFbLoads);
    Serial.print("/");
    Serial.print(imuCapture.failedFastLoads() - prevFailLoads);
    Serial.print(" batchUs=");
    Serial.print(imuCapture.lastBatchReadUs());
    Serial.print("/");
    Serial.print(imuCapture.lastBatchExtractUs());
    Serial.print(" pass=");
    Serial.print(loopPasses - prevLoopPasses);
    Serial.print(" pin=");
    Serial.print(imuCapture.pinGateOk() ? "ok" : "fail");
    static uint32_t prevWatermarkIrqs = 0;
    Serial.print(" wmfire=");
    Serial.print(imuCapture.watermarkIrqCount() - prevWatermarkIrqs);
    prevWatermarkIrqs = imuCapture.watermarkIrqCount();
    // INT1 GPIO level transitions (independent of the IRQ path): 0 = the
    // pin never changed level (permanent backlog holds it high — the
    // reason wmfire reads 0); ≈2 per drain batch once the FIFO dips
    // below the watermark between drains.
    static uint32_t prevLevelEdges = 0;
    Serial.print(" wmedge=");
    Serial.print(imuCapture.watermarkLevelEdges() - prevLevelEdges);
    prevLevelEdges = imuCapture.watermarkLevelEdges();
    prevFastLoads = imuCapture.fastBatchLoads();
    prevFbLoads = imuCapture.fallbackLoads();
    prevFailLoads = imuCapture.failedFastLoads();
    prevLoopPasses = loopPasses;
    Serial.print(" imu=");
    Serial.println(imuCapture.hardwareOk() ? "ok" : "FAIL");
    rateAccum = 0;
    // Drain probe AFTER the first heartbeat (see runDrainProbe): setup()
    // and heartbeat #1 are never held hostage by a probe fault/hang, and
    // the PROBE phase lines print with the serial port already open —
    // the last line seen pinpoints any faulting step on hardware.
    static uint32_t heartbeatCount = 0;
    heartbeatCount++;
    if (heartbeatCount == 1) {
      imuCapture.runDrainProbe();
    }
    bleService.setFifoOverflows(imuCapture.fifoOverflows());  // identity
    bleService.setDiscardedChunks(discardedChunks);           // identity
    bleService.setTxStalls(bleService.txStalls());            // identity
  }

  delay(1);
}
