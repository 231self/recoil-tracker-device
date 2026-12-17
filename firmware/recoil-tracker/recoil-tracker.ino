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
#include "chunk_queue.h"
#include "contract_framing.h"
#include "imu_capture.h"
#include "segmentation.h"
#include "shot_model.h"

static const char kFirmwareVersion[] = "0.2.0-dev";

static ImuCapture imuCapture;
static ble::Service bleService;
static capture::Segmenter segmenter;

// Session lifecycle: monotonic ms since session start is the contract
// timestamp domain (protocol README "Timestamps, epoch, clock domain").
static char sessionId[32];
static uint32_t sessionStartMs = 0;
static bool sessionActive = false;
static uint32_t nextChunkSeq = 0;    // next chunk index to assign
static uint32_t droppedSegments = 0;  // segments not queued (queue full / serialize)

// Bounded queue of serialized chunks awaiting the app's SyncAck. The app
// drains it continuously while the session runs; session-stop waits for
// every queued chunk to be acked before queueing the terminal marker.
static ble::SerializedChunkQueue chunkQueue;
static bool chunkAwaitingAck = false;   // queue front handed to the pump
static uint32_t chunkAwaitingIndex = 0;  // its chunk index
static bool anyChunkQueued = false;      // any chunk queued this session
static bool terminalMarkerPending = false;  // sent after the queue drains
static uint32_t discardedChunks = 0;     // failed serialization -> identity
static uint32_t nonFiniteDroppedAtBoundary = 0;  // belt at ring->segmenter

// Session record claim (protocol/gatt-binding.md record-summary):
// recordCount + SHA-256 over the session's full canonical segments array.
static rt::Sha256 sessionHash;
static uint32_t sessionRecordCount = 0;
static const char kEmptyListHash[] =
    "4f53cda18c2baa0c0354bb5f9a3ecbe5ed12ab4d8e11ba873c2f11161202b945";

static void setDiscardedChunksMirror() {
  bleService.setDiscardedChunks(discardedChunks);
}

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
  nextChunkSeq = 0;
  chunkQueue.clear();
  chunkAwaitingAck = false;
  chunkAwaitingIndex = 0;
  anyChunkQueued = false;
  terminalMarkerPending = false;
  droppedSegments = 0;
  bleService.cancelTx();  // never let a stale queued send survive a restart
  capture::SegmenterConfig segConfig;
  segmenter.reset(segConfig);

  // Session record claim restarts with the session.
  sessionHash.init();
  sessionHash.update(reinterpret_cast<const uint8_t*>("["), 1);
  sessionRecordCount = 0;
  bleService.setRecordSummary(0, kEmptyListHash);
  // Refresh the identity counters for the new session at once: FIFO
  // overflows reset with the capture session; discardedChunks stays
  // boot-monotonic so the app records its baseline right after start.
  bleService.setFifoOverflows(imuCapture.fifoOverflows());
  setDiscardedChunksMirror();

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
  // Terminal transfer marker (gatt-binding.md): sent only after every
  // queued chunk has been transmitted AND acked, so ending a session syncs
  // the whole queue first. An empty session sends no terminal.
  if (anyChunkQueued) {
    terminalMarkerPending = true;
  }
  Serial.println("session stop");
}

// Hands the queue head to the async fragment pump when nothing is being
// acknowledged yet. The chunk stays in its queue slot (stable pointer)
// until the matching SyncAck pops it.
static void submitQueueHeadIfIdle() {
  if (chunkAwaitingAck || chunkQueue.empty()) return;
  const ble::SerializedChunkQueue::Chunk& head = chunkQueue.front();
  chunkAwaitingAck = true;
  chunkAwaitingIndex = head.index;
  notifyOrLogChunk(head.data, head.length, head.index);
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

// Serialize one segment into the next free queue slot; only a committed
// chunk enters the record-summary claim (so a dropped segment can never
// create a mismatch against what the app can actually receive).
static void emitSegment(const contract::SegmentRecord& seg) {
  char* slot = chunkQueue.writeTail();
  if (slot == nullptr) {
    // Bounded queue: never overwrite an unacked chunk and never spill.
    // Keep trying to drain the head (sync starts automatically once a
    // central is subscribed); record the loss in the identity's
    // discardedChunks so the app flags the session instead of finalizing
    // it as complete. The dropped segment is not added to the claim.
    droppedSegments++;
    discardedChunks++;
    setDiscardedChunksMirror();
    submitQueueHeadIfIdle();
    Serial.println("segment dropped (queue full)");
    return;
  }
  contract::SyncChunk chunk;
  chunk.sessionId = sessionId;
  chunk.chunkIndex = int32_t(nextChunkSeq);
  chunk.segments = &seg;
  chunk.segmentCount = 1;

  int len = contract::serializeChunk(
      chunk, slot, ble::SerializedChunkQueue::kSlotBytes);
  if (len < 0) {
    // Fail closed: serialization aborted (non-finite value, buffer
    // overflow) — discard the WHOLE chunk, never notify/log partial JSON.
    discardedChunks++;
    droppedSegments++;
    setDiscardedChunksMirror();
    Serial.println("chunk discarded (serialize failed)");
    return;
  }
  uint32_t index = nextChunkSeq;
  if (!chunkQueue.commitTail(index, size_t(len))) {
    droppedSegments++;
    discardedChunks++;
    setDiscardedChunksMirror();
    Serial.println("chunk discarded (queue commit failed)");
    return;
  }
  nextChunkSeq++;
  anyChunkQueued = true;
  recordSegment(seg);  // claim only chunks the queue actually holds
  Serial.print("chunk enqueued index=");
  Serial.print(index);
  Serial.print(" bytes=");
  Serial.print(len);
  Serial.print(" label=");
  Serial.print(contract::labelWireName(seg.label));
  if (seg.label == contract::Label::Recoil) {
    const shot::PatternResult& p = segmenter.lastPattern();
    Serial.print(" phases=");
    Serial.print(p.triggerPhase ? 'T' : '-');
    Serial.print(p.shotPhase ? 'S' : '-');
    Serial.print(p.slideRearImpact ? 'R' : '-');
    Serial.print(p.slideReturn ? 'B' : '-');
    Serial.print(p.feedPhase ? 'F' : '-');
  }
  Serial.print(" queue=");
  Serial.println(chunkQueue.size());
  submitQueueHeadIfIdle();
}

// Empty-chunk contract self-check: SHA-256 of the canonical empty segments
// array must equal the pinned golden hash (protocol/golden/empty-list.json).
// First-order analytic G45 / 120 gr 9mm slide-cycle prediction (printed
// once at boot; no detection behaviour depends on it yet).
static void printShotModel() {
  const shot::FirearmProfile gun = shot::glock45Profile();
  const shot::CartridgeProfile ammo = shot::cartridge120Gr9mm();
  const shot::SlidePrediction p = shot::predictSlide(gun, ammo);
  Serial.print("shot-model gun=");
  Serial.print(gun.name);
  Serial.print(" ammo=");
  Serial.print(ammo.name);
  Serial.print(" impulse=");
  Serial.print(p.totalRecoilImpulseNs, 2);
  Serial.print("Ns freeV=");
  Serial.print(p.freeRecoilVelocityMps, 2);
  Serial.print("m/s freeE=");
  Serial.print(p.freeRecoilEnergyJ, 2);
  Serial.print("J springWork=");
  Serial.print(p.springWorkJ, 2);
  Serial.print("J minSlideV=");
  Serial.print(p.minSlideVelocityMps, 2);
  Serial.print("m/s halfCycle=");
  Serial.print(p.halfCycleMs, 1);
  Serial.print("ms rearImpact=");
  Serial.print(p.rearImpactMs, 1);
  Serial.println("ms");
}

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
  printShotModel();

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
        // accepted → drop the oldest queued chunk and immediately hand the
        // next queued chunk to the pump (continuous sync). Rejected → keep
        // the head queued and re-send it (resumable).
        if (chunkAwaitingAck && cmd.chunkIndex == int32_t(chunkAwaitingIndex) &&
            !chunkQueue.empty() &&
            chunkQueue.front().index == chunkAwaitingIndex) {
          const ble::SerializedChunkQueue::Chunk& head = chunkQueue.front();
          if (cmd.accepted) {
            chunkAwaitingAck = false;
            chunkQueue.popFront();
            Serial.print("ack chunk ");
            Serial.println(cmd.chunkIndex);
            submitQueueHeadIfIdle();
          } else {
            Serial.print("nack chunk, resent ");
            Serial.println(chunkAwaitingIndex);
            notifyOrLogChunk(head.data, head.length, head.index);
          }
        }
        break;
      case Type::Resume:
        // Resume-from-index: re-send the retained queue head when the app
        // asks for it (acked chunks have already been removed).
        if (!chunkQueue.empty() &&
            cmd.fromIndex == int32_t(chunkQueue.front().index)) {
          const ble::SerializedChunkQueue::Chunk& head = chunkQueue.front();
          chunkAwaitingAck = true;
          chunkAwaitingIndex = head.index;
          notifyOrLogChunk(head.data, head.length, head.index);
          Serial.print("resume resent chunk ");
          Serial.println(head.index);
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
  // Drain before terminal: the stop marker follows the last acked chunk.
  if (terminalMarkerPending && chunkQueue.empty() && !chunkAwaitingAck &&
      !bleService.txActive()) {
    terminalMarkerPending = false;
    anyChunkQueued = false;
    notifyOrLogChunk("", 0, nextChunkSeq);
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
      emitSegment(seg);  // queues + claims on success; drops honestly if full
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
    Serial.print(" shots=");
    Serial.print(segmenter.shotConfirmations());
    Serial.print(" segDropped=");
    Serial.print(droppedSegments);
    Serial.print(" chunk=");
    Serial.print(chunkAwaitingAck ? "inflight" : "idle");
    Serial.print(" queue=");
    Serial.print(chunkQueue.size());
    Serial.print("/");
    Serial.print(ble::SerializedChunkQueue::kSlots);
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
