// BLE GATT service exposing the tracker sync contract over BLE
// (ArduinoBLE, nRF52840).
//
// The normative binding is protocol/gatt-binding.md (contract v1) — this
// file implements it; UUID scheme 54524bXX-<contractVersion>-4000-8000-
// 54524b53594e (XX = 00 service, 01..05 characteristics):
//   01 identity       READ     UTF-8 JSON {deviceId,model,firmware,
//                              algorithmVersion,fifoOverflows}
//   02 session        READ     UTF-8 JSON {"sessionId":"s-…"}
//   03 record-summary READ     ASCII "<recordCount>:<contentHash>"
//   04 record-data    NOTIFY   SyncChunk JSON fragmented: first fragment
//                              = header "#<chunkIndex>|<totalLen>|" plus
//                              first payload bytes, then raw continuation;
//                              terminal marker = totalLen 0
//   05 control        WRITE    SyncAck JSON or {"command":"resume",
//                              "fromIndex":N}
#ifndef RECOIL_TRACKER_BLE_SERVICE_H
#define RECOIL_TRACKER_BLE_SERVICE_H

#include <Arduino.h>
#include <ArduinoBLE.h>
#include <stdint.h>

namespace ble {

// GATT UUIDs (protocol/gatt-binding.md — mirrored by apps BleDefinitions).
static const char kServiceUuid[] = "54524b00-0001-4000-8000-54524b53594e";
static const char kIdentityCharUuid[] = "54524b01-0001-4000-8000-54524b53594e";
static const char kSessionCharUuid[] = "54524b02-0001-4000-8000-54524b53594e";
static const char kSummaryCharUuid[] = "54524b03-0001-4000-8000-54524b53594e";
static const char kRecordsCharUuid[] = "54524b04-0001-4000-8000-54524b53594e";
static const char kControlCharUuid[] = "54524b05-0001-4000-8000-54524b53594e";

static const char kDeviceLocalName[] = "RecoilTracker";
static const char kDeviceModel[] = "Nano 33 BLE Sense Rev2";

// Fragment pacing (mid-send stall fix): ArduinoBLE's notify path busy-
// waits for TX credits inside HCI.sendAclPkt (while (_pendingPkt >=
// _maxPkt) poll()), so a back-to-back fragment blast wedges the whole
// loop. Sends are therefore paced adaptively: back off when a send blocks,
// speed up when sends are fast.
static constexpr uint32_t kTxInitialIntervalUs = 30000;  // conservative start
static constexpr uint32_t kTxMinIntervalUs = 5000;       // never faster
static constexpr uint32_t kTxMaxIntervalUs = 100000;     // backoff cap
static constexpr uint32_t kTxStallThresholdUs = 5000;    // send blocked >= 5 ms
static constexpr uint32_t kTxFastShrinkStreak = 32;      // fast sends before speed-up

// Minimum ATT payload (MTU 23 - 3 header bytes) used for record-data
// fragments; larger negotiated MTUs may carry larger fragments, but 20
// bytes always works and this firmware cannot query the negotiated MTU.
static constexpr size_t kFragmentBytes = 20;

struct ControlCommand {
  enum class Type { None, Ack, Resume, SessionStart, SessionStop };
  Type type = Type::None;
  int32_t chunkIndex = -1;    // Ack (SyncAck.chunkIndex)
  int32_t fromIndex = -1;     // Resume ({"command":"resume","fromIndex":N})
  int32_t recordCount = -1;   // Ack
  bool accepted = false;      // Ack
  char contentHash[65] = {};  // Ack
};

class Service {
 public:
  // Advertises the service and initializes identity (deviceId derived from
  // the nRF52840 FICR), session, record-summary (empty session) and
  // control values. algorithmVersion is the provenance stamp the firmware
  // puts on segments.
  bool begin(const char* firmwareVersion, const char* sessionId,
             int32_t algorithmVersion);

  // Polls the stack and parses at most one pending control write.
  void poll();

  bool connected() const;

  // Updates the READ-only session characteristic ({"sessionId":"…"}).
  void setSessionId(const char* sessionId);

  // Updates the record-summary claim ("<count>:<hash>").
  void setRecordSummary(uint32_t recordCount, const char* contentHash65);

  // Updates identity's diagnostic counters (monotonic per boot).
  void setFifoOverflows(uint32_t fifoOverflows);
  void setDiscardedChunks(uint32_t discardedChunks);
  void setTxStalls(uint32_t txStalls);

  // Starts an async, paced send of one SyncChunk JSON (or the terminal
  // marker when len == 0) per protocol/gatt-binding.md: header
  // "#<chunkIndex>|<totalLen>|" immediately followed by payload bytes in
  // the first fragment. pumpTx() then transmits at most ONE fragment per
  // call and resumes where it left off — no resume command is needed
  // mid-send (resume stays for true disconnect recovery).
  void queueChunk(const char* json, size_t len, uint32_t chunkIndex);
  void pumpTx();  // call every loop pass
  bool txActive() const { return txActive_; }
  size_t txProgress() const { return txOffset_; }  // payload bytes sent
  uint32_t txStalls() const { return txStalls_; }

  // Pops the parsed control command, if any.
  bool takeCommand(ControlCommand& out);

 private:
  bool parseControl(const char* json, size_t len, ControlCommand& out);
  void writeIdentity();
  bool sendNextFragment();  // one fragment; false = nothing sent (retry)

  char deviceId_[17] = {};   // 16 hex chars + NUL (FICR DEVICEID)
  char firmware_[32] = {};
  int32_t algorithmVersion_ = 0;
  uint32_t fifoOverflows_ = 0;
  uint32_t discardedChunks_ = 0;
  uint32_t txStalls_ = 0;  // sends that blocked in the BLE stack or failed

  // Async fragment-send state (see queueChunk/pumpTx).
  const char* txJson_ = nullptr;
  size_t txTotal_ = 0;
  size_t txOffset_ = 0;
  uint32_t txChunkIndex_ = 0;
  bool txActive_ = false;
  bool txHeaderPending_ = true;
  uint32_t txIntervalUs_ = kTxInitialIntervalUs;
  uint32_t txLastSendUs_ = 0;
  uint32_t txFastStreak_ = 0;

  BLEService service_{kServiceUuid};
  BLEStringCharacteristic identityChar_{kIdentityCharUuid, BLERead, 256};
  BLEStringCharacteristic sessionChar_{kSessionCharUuid, BLERead, 64};
  BLEStringCharacteristic summaryChar_{kSummaryCharUuid, BLERead, 96};
  BLECharacteristic recordsChar_{kRecordsCharUuid, BLENotify, 32};
  BLECharacteristic controlChar_{kControlCharUuid, BLEWrite, 220};

  ControlCommand pending_;
  bool hasPending_ = false;
};

}  // namespace ble

#endif  // RECOIL_TRACKER_BLE_SERVICE_H
