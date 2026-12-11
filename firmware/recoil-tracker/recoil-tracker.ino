// Recoil tracker firmware — Nano 33 BLE Sense Rev2 (nRF52840 + BMI270).
//
// Capture: 1600 Hz accel+gyro FIFO (imu_capture), drained into a ring
// buffer of raw SI samples (m/s^2, rad/s) per protocol/README.md.
// Framing: SegmentRecord/SyncChunk canonical JSON + SHA-256 contentHash
// (contract_framing), byte-compatible with protocol/golden/.
// BLE: GATT service emitting SyncChunk JSON (ble_service), UUIDs in
// firmware/README.md.
//
// Build: arduino-cli compile --fqbn arduino:mbed_nano:nano33ble \
//           firmware/recoil-tracker
#include <Arduino.h>

#include "contract_framing.h"
#include "imu_capture.h"

#ifndef RECOIL_TRACKER_RENODE
#include "ble_service.h"
#endif

#ifdef RECOIL_TRACKER_RENODE
// Renode maps the nRF52840 UART (sysbus.uart0) — USB serial is not
// emulated (same routing as nano-serial-check).
auto& console = Serial1;
#else
auto& console = Serial;
#endif

static const char kFirmwareVersion[] = "0.2.0-dev";

static ImuCapture capture;
#ifndef RECOIL_TRACKER_RENODE
static ble::Service bleService;
#endif

// Session lifecycle: monotonic ms since session start is the contract
// timestamp domain (protocol README "Timestamps, epoch, clock domain").
static char sessionId[32];
static uint32_t sessionStartMs = 0;
static bool sessionActive = false;
static uint32_t segmentSeq = 0;    // next segment id: s<segmentSeq>
static uint32_t chunkSeq = 0;      // next chunk index to build

// In-flight chunk: buffered until the app acks it (SyncAck), so transfer
// resumes exactly once after a disconnect (sync-contract spec).
static char chunkBuf[16384];
static bool chunkInFlight = false;
static uint32_t chunkInFlightIndex = 0;

static void startSession() {
  sessionStartMs = millis();
  sessionActive = true;
  segmentSeq = 0;
  chunkSeq = 0;
  chunkInFlight = false;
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
           (unsigned long)sessionStartMs,
           (unsigned)(random() & 0xffff));
#ifndef RECOIL_TRACKER_RENODE
  bleService.setSessionRecord(sessionId);
#endif
  capture.begin(sessionStartMs);
  console.print("session start ");
  console.println(sessionId);
}

static void stopSession() {
  sessionActive = false;
  console.println("session stop");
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
  console.print(ok ? "SELF_CHECK_OK empty-list " : "SELF_CHECK_FAIL empty-list ");
  console.println(hash);
  return ok;
}

void setup() {
  console.begin(115200);
  console.print("recoil-tracker firmware ");
  console.print(kFirmwareVersion);
  console.print(" contract ");
  console.println(contract::kContractVersion);

  runEmptyListSelfCheck();

  startSession();

#ifndef RECOIL_TRACKER_RENODE
  if (!bleService.begin(kFirmwareVersion, sessionId)) {
    console.println("BLE init failed");
  } else {
    console.print("BLE advertising as ");
    console.println(ble::kDeviceLocalName);
  }
#endif
}

void loop() {
#ifndef RECOIL_TRACKER_RENODE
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
          console.print("ack chunk ");
          console.println(chunkInFlightIndex);
        }
        break;
      case Type::Resume:
        console.print("resume from chunk ");
        console.println(cmd.chunkIndex);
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
#endif

  // Capture: drain FIFO into the ring buffer.
  capture.poll();
  ImuCapture::Sample sample;
  size_t drained = 0;
  while (capture.pop(sample)) {
    drained++;
  }

  static uint32_t lastHeartbeatMs = 0;
  uint32_t now = millis();
  if (now - lastHeartbeatMs >= 5000) {
    lastHeartbeatMs = now;
    // Exercise the full envelope path with a legal empty chunk (empty
    // chunks are legal and still hash — sync-contract.schema.json).
    contract::SyncChunk empty{sessionId, int32_t(chunkSeq), nullptr, 0};
    int chunkLen = contract::serializeChunk(empty, chunkBuf, sizeof chunkBuf);
    console.print("heartbeat session=");
    console.print(sessionId);
    console.print(" active=");
    console.print(sessionActive ? 1 : 0);
    console.print(" drained=");
    console.print(drained);
    console.print(" ring=");
    console.print(capture.available());
    console.print(" dropped=");
    console.print(capture.droppedSamples());
    console.print(" saturated=");
    console.print(capture.saturatedSamples());
    console.print(" chunkBytes=");
    console.print(chunkLen);
    console.print(" imu=");
    console.println(capture.hardwareOk() ? "ok" : "FAIL");
  }

  delay(1);
}
