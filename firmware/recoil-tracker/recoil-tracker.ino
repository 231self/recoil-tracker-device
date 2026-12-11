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
static bool chunkInFlight = false;
static uint32_t chunkInFlightIndex = 0;

static void startSession() {
  sessionStartMs = millis();
  sessionActive = true;
  chunkSeq = 0;
  chunkInFlight = false;
  capture::SegmenterConfig segConfig;
  segmenter.reset(segConfig);
  // Session id: session-start ms + boot-random suffix so ids are unique
  // across reboots without an RTC. Seed from the nRF52840 FICR DEVICEID[0]
  // (read-only factory register at 0x10000060, Nordic PS).
  static bool seeded = false;
  if (!seeded) {
    randomSeed(*reinterpret_cast<volatile uint32_t*>(0x10000060UL) ^
               micros());
    seeded = true;
  }
  snprintf(sessionId, sizeof sessionId, "s-%08lx-%04x",
           (unsigned long)sessionStartMs, (unsigned)(random() & 0xffff));
  bleService.setSessionRecord(sessionId);
  imuCapture.begin(sessionStartMs);
  Serial.print("session start ");
  Serial.println(sessionId);
}

static void stopSession() {
  sessionActive = false;
  Serial.println("session stop");
}

static void notifyOrLogChunk(const char* json, size_t len, uint32_t index) {
  if (bleService.connected()) {
    bleService.notifyChunk(json, len, index);
  } else {
    Serial.print("chunk (offline) index=");
    Serial.print(index);
    Serial.print(" bytes=");
    Serial.println(len);
  }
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
    Serial.println("segment dropped (chunk buffer overflow)");
    return;
  }
  chunkInFlight = true;
  chunkInFlightIndex = chunkSeq;
  notifyOrLogChunk(chunkBuf, size_t(len), chunkInFlightIndex);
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

  if (!bleService.begin(kFirmwareVersion, sessionId)) {
    Serial.println("BLE init failed");
  } else {
    Serial.print("BLE advertising as ");
    Serial.println(ble::kDeviceLocalName);
  }
}

void loop() {
  bleService.poll();

  ble::ControlCommand cmd;
  if (bleService.takeCommand(cmd)) {
    using Type = ble::ControlCommand::Type;
    switch (cmd.type) {
      case Type::Ack:
        // accepted → chunk delivered exactly once; anything else → resend.
        if (chunkInFlight && cmd.chunkIndex == int32_t(chunkInFlightIndex)) {
          chunkInFlight = false;
          chunkSeq++;
          Serial.print("ack chunk ");
          Serial.println(chunkInFlightIndex);
        }
        break;
      case Type::Resume:
        // Resume-from-index: re-send the retained in-flight chunk when the
        // app asks for it (chunks already acked are gone in this skeleton).
        if (chunkInFlight && cmd.chunkIndex == int32_t(chunkInFlightIndex)) {
          notifyOrLogChunk(chunkBuf, strlen(chunkBuf), chunkInFlightIndex);
          Serial.print("resume resent chunk ");
          Serial.println(chunkInFlightIndex);
        } else {
          Serial.print("resume ignored for chunk ");
          Serial.println(cmd.chunkIndex);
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

  // Capture -> ring buffer -> segmenter -> chunk framing.
  imuCapture.poll();
  ImuCapture::Sample sample;
  size_t drained = 0;
  while (imuCapture.pop(sample)) {
    drained++;
    if (!sessionActive) continue;
    contract::SegmentRecord seg;
    if (segmenter.push(sample, seg)) {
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
    Serial.print(" drained=");
    Serial.print(drained);
    Serial.print(" ring=");
    Serial.print(imuCapture.available());
    Serial.print(" dropped=");
    Serial.print(imuCapture.droppedSamples());
    Serial.print(" saturated=");
    Serial.print(imuCapture.saturatedSamples());
    Serial.print(" segments=");
    Serial.print(segmenter.segmentsEmitted());
    Serial.print(" segDropped=");
    Serial.print(droppedSegments);
    Serial.print(" chunk=");
    Serial.print(chunkInFlight ? "inflight" : "idle");
    Serial.print(" imu=");
    Serial.println(imuCapture.hardwareOk() ? "ok" : "FAIL");
  }

  delay(1);
}
