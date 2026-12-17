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

#include "tx_pump.h"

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

  // Queues one SyncChunk JSON (or the terminal marker when len == 0) per
  // protocol/gatt-binding.md for paced async transmission. Queueing does
  // NOT require a connection: a chunk queued while no central is present
  // starts transmitting by itself once a central is connected and
  // record-data is subscribed (pumpTx evaluates readiness every loop
  // pass). pumpTx() then transmits at most ONE fragment per call and
  // resumes where it left off — no resume command is needed to start or
  // continue a transfer (resume stays for re-sending from an index).
  void queueChunk(const char* json, size_t len, uint32_t chunkIndex);
  void cancelTx();  // drop queued/in-flight send state (session restart)
  void pumpTx();    // call every loop pass

  // Observability (heartbeat): the pump's readiness state is readable
  // directly so a silent TX failure shows its reason on one line.
  bool txActive() const { return pump_.active(); }
  size_t txProgress() const { return pump_.progress(); }
  const char* txState();  // idle|queued|blocked|waiting-cccd|sending|sent|err
  uint32_t txAttempts() const { return pump_.attempts(); }
  uint32_t txFragmentsSent() const { return pump_.fragmentsSent(); }
  uint32_t txBytesSent() const { return pump_.bytesSent(); }
  uint32_t txStalls() const { return pump_.stalls(); }

  // Pops the parsed control command, if any.
  bool takeCommand(ControlCommand& out);

 private:
  bool parseControl(const char* json, size_t len, ControlCommand& out);
  void writeIdentity();
  TxPumpInputs pumpInputs();   // BLE readiness snapshot (subscribed() is non-const in ArduinoBLE)
  // Sends one planned fragment; on success writes how many payload bytes
  // the ATT notification actually carried (MTU truncation included).
  bool sendNextFragment(const TxPump::Plan& plan, size_t* payloadSent);

  char deviceId_[17] = {};   // 16 hex chars + NUL (FICR DEVICEID)
  char firmware_[32] = {};
  int32_t algorithmVersion_ = 0;
  uint32_t fifoOverflows_ = 0;
  uint32_t discardedChunks_ = 0;
  uint32_t txStallsMirror_ = 0;  // identity JSON mirror of pump stalls

  // Fragment-send state machine (pure — see tx_pump.h).
  TxPump pump_;

  BLEService service_{kServiceUuid};
  BLEStringCharacteristic identityChar_{kIdentityCharUuid, BLERead, 256};
  BLEStringCharacteristic sessionChar_{kSessionCharUuid, BLERead, 64};
  BLEStringCharacteristic summaryChar_{kSummaryCharUuid, BLERead, 96};
  BLECharacteristic recordsChar_{kRecordsCharUuid, BLENotify, TxPump::kMaxFragmentBytes};
  BLECharacteristic controlChar_{kControlCharUuid, BLEWrite, 220};

  ControlCommand pending_;
  bool hasPending_ = false;
};

}  // namespace ble

#endif  // RECOIL_TRACKER_BLE_SERVICE_H
