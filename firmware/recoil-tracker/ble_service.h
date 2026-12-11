// BLE GATT service exposing the tracker sync contract over BLE
// (ArduinoBLE, nRF52840). UUIDs are mirrored by the apps' BleDefinitions
// and documented prominently in firmware/README.md — treat them as wire
// constants (changing one is a breaking change for the apps).
//
// Characteristics:
//   identity  READ             firmware + contract version JSON
//   session   READ / WRITE     SessionRecord JSON (sessionId +
//                              phoneClockAnchor; the app writes the anchor
//                              at sync, firmware echoes it back)
//   records   NOTIFY           SyncChunk JSON, sent as a header notify
//                              (#<chunkIndex>|<byteLength>) followed by raw
//                              20-byte slices (safe under the minimum ATT
//                              MTU of 23); the app reassembles, parses, and
//                              acks via control
//   control   WRITE            SyncAck JSON from the app
//                              ({"sessionId":...,"chunkIndex":N,
//                                "recordCount":N,"contentHash":"...",
//                                "accepted":true}) or command JSON
//                              ({"command":"resume","chunkIndex":N} |
//                               {"command":"session-start"} |
//                               {"command":"session-stop"})
#ifndef RECOIL_TRACKER_BLE_SERVICE_H
#define RECOIL_TRACKER_BLE_SERVICE_H

#include <Arduino.h>
#include <ArduinoBLE.h>
#include <stdint.h>

namespace ble {

// GATT UUIDs — mirrored by apps BleDefinitions (firmware/README.md).
static const char kServiceUuid[] = "52540001-0000-4d42-9a10-000000000000";
static const char kIdentityCharUuid[] = "52540002-0000-4d42-9a10-000000000000";
static const char kSessionCharUuid[] = "52540003-0000-4d42-9a10-000000000000";
static const char kRecordsCharUuid[] = "52540004-0000-4d42-9a10-000000000000";
static const char kControlCharUuid[] = "52540005-0000-4d42-9a10-000000000000";

static const char kDeviceLocalName[] = "RecoilTracker";

// Minimum ATT payload (MTU 23 - 3 header bytes) used for records slices.
static constexpr size_t kSliceBytes = 20;

struct ControlCommand {
  enum class Type { None, Ack, Resume, SessionStart, SessionStop };
  Type type = Type::None;
  int32_t chunkIndex = -1;    // Ack / Resume
  int32_t recordCount = -1;   // Ack
  bool accepted = false;      // Ack
  char contentHash[65] = {};  // Ack
};

class Service {
 public:
  // Advertises the service; identity carries firmwareVersion + contract
  // versions; session is initialized with the given sessionId and a zeroed
  // phoneClockAnchor (the app overwrites the anchor at sync).
  bool begin(const char* firmwareVersion, const char* sessionId);

  // Polls the stack and parses at most one pending control write.
  void poll();

  bool connected() const;

  // Replaces the session characteristic value (SessionRecord JSON).
  void setSessionRecord(const char* sessionId);

  // Notifies one SyncChunk JSON: header notify + raw slices.
  void notifyChunk(const char* json, size_t len, uint32_t chunkIndex);

  // Pops the parsed control command, if any.
  bool takeCommand(ControlCommand& out);

 private:
  bool parseControl(const char* json, size_t len, ControlCommand& out);

  BLEService service_{kServiceUuid};
  BLEStringCharacteristic identityChar_{kIdentityCharUuid, BLERead, 128};
  BLEStringCharacteristic sessionChar_{kSessionCharUuid,
                                      BLERead | BLEWrite, 192};
  BLECharacteristic recordsChar_{kRecordsCharUuid, BLENotify, 32};
  BLECharacteristic controlChar_{kControlCharUuid, BLEWrite, 220};

  ControlCommand pending_;
  bool hasPending_ = false;
};

}  // namespace ble

#endif  // RECOIL_TRACKER_BLE_SERVICE_H
