#include "ble_service.h"

#include <string.h>

#include "contract_framing.h"

namespace ble {

namespace {

// nRF52840 FICR.DEVICEID[0..1] (read-only factory registers, Nordic PS) —
// stable per-device identity bytes for the identity characteristic.
void readDeviceIdHex(char out[17]) {
  uint32_t d0 = *reinterpret_cast<volatile uint32_t*>(0x10000060UL);
  uint32_t d1 = *reinterpret_cast<volatile uint32_t*>(0x10000064UL);
  snprintf(out, 17, "%08lx%08lx", (unsigned long)d0, (unsigned long)d1);
}

// Minimal JSON field extraction for control payloads (the contract fixes
// key names, so a strstr scan is sufficient — no full parser needed on the
// write path).
const char* findKey(const char* json, const char* key) {
  char pattern[40];
  snprintf(pattern, sizeof pattern, "\"%s\"", key);
  const char* p = strstr(json, pattern);
  if (!p) return nullptr;
  p += strlen(pattern);
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
  if (*p != ':') return nullptr;
  return p + 1;
}

bool parseInt(const char* json, const char* key, int32_t& out) {
  const char* p = findKey(json, key);
  if (!p) return false;
  char* end = nullptr;
  long v = strtol(p, &end, 10);
  if (end == p) return false;
  out = int32_t(v);
  return true;
}

bool parseQuoted(const char* json, const char* key, char* out, size_t cap) {
  const char* p = findKey(json, key);
  if (!p || *p != '"' || cap == 0) return false;
  p++;
  size_t n = 0;
  while (*p && *p != '"') {
    if (n + 1 >= cap) return false;
    out[n++] = *p++;
  }
  if (*p != '"') return false;
  out[n] = '\0';
  return true;
}

}  // namespace

void Service::writeIdentity() {
  char identity[256];
  snprintf(identity, sizeof identity,
           "{\"deviceId\":\"%s\",\"model\":\"%s\",\"firmware\":\"%s\","
           "\"algorithmVersion\":%ld,\"fifoOverflows\":%lu,"
           "\"discardedChunks\":%lu}",
           deviceId_, kDeviceModel, firmware_, (long)algorithmVersion_,
           (unsigned long)fifoOverflows_, (unsigned long)discardedChunks_);
  identityChar_.writeValue(identity);
}

bool Service::begin(const char* firmwareVersion, const char* sessionId,
                    int32_t algorithmVersion) {
  readDeviceIdHex(deviceId_);
  snprintf(firmware_, sizeof firmware_, "%s", firmwareVersion);
  algorithmVersion_ = algorithmVersion;
  fifoOverflows_ = 0;
  discardedChunks_ = 0;
  writeIdentity();

  setSessionId(sessionId);
  setRecordSummary(0, "4f53cda18c2baa0c0354bb5f9a3ecbe5ed12ab4d8e11ba873c2f11161202b945");

  service_.addCharacteristic(identityChar_);
  service_.addCharacteristic(sessionChar_);
  service_.addCharacteristic(summaryChar_);
  service_.addCharacteristic(recordsChar_);
  service_.addCharacteristic(controlChar_);

  if (!BLE.begin()) return false;
  BLE.setLocalName(kDeviceLocalName);
  BLE.setAdvertisedService(service_);
  BLE.addService(service_);
  BLE.advertise();
  return true;
}

void Service::poll() {
  BLE.poll();
  if (hasPending_ || !controlChar_.written()) return;

  char payload[224];
  int len = controlChar_.valueLength();
  if (len <= 0 || size_t(len) >= sizeof payload) return;  // written() clears
  controlChar_.readValue(payload, len);
  payload[len] = '\0';

  hasPending_ = parseControl(payload, size_t(len), pending_);
}

bool Service::parseControl(const char* json, size_t len, ControlCommand& out) {
  (void)len;
  out = ControlCommand{};

  char command[24];
  if (parseQuoted(json, "command", command, sizeof command)) {
    if (strcmp(command, "resume") == 0) {
      // Binding command: {"command":"resume","fromIndex":N}
      out.type = ControlCommand::Type::Resume;
      return parseInt(json, "fromIndex", out.fromIndex);
    }
    // Firmware-local bench commands (not part of the normative binding —
    // see firmware/README.md).
    if (strcmp(command, "session-start") == 0) {
      out.type = ControlCommand::Type::SessionStart;
      return true;
    }
    if (strcmp(command, "session-stop") == 0) {
      out.type = ControlCommand::Type::SessionStop;
      return true;
    }
    return false;
  }

  // SyncAck envelope from the app (sync-contract.schema.json).
  if (strstr(json, "contentHash") != nullptr) {
    out.type = ControlCommand::Type::Ack;
    bool ok = parseInt(json, "chunkIndex", out.chunkIndex);
    ok = parseInt(json, "recordCount", out.recordCount) && ok;
    ok = parseQuoted(json, "contentHash", out.contentHash,
                     sizeof out.contentHash) &&
         ok;
    const char* accepted = findKey(json, "accepted");
    if (!accepted) return false;
    out.accepted = (strncmp(accepted, "true", 4) == 0);
    return ok;
  }
  return false;
}

bool Service::takeCommand(ControlCommand& out) {
  if (!hasPending_) return false;
  out = pending_;
  hasPending_ = false;
  return true;
}

bool Service::connected() const { return BLE.connected(); }

void Service::setSessionId(const char* sessionId) {
  char record[64];
  snprintf(record, sizeof record, "{\"sessionId\":\"%s\"}", sessionId);
  sessionChar_.writeValue(record);
}

void Service::setRecordSummary(uint32_t recordCount, const char* contentHash65) {
  char summary[96];
  snprintf(summary, sizeof summary, "%lu:%s", (unsigned long)recordCount,
           contentHash65);
  summaryChar_.writeValue(summary);
}

void Service::setFifoOverflows(uint32_t fifoOverflows) {
  if (fifoOverflows == fifoOverflows_) return;
  fifoOverflows_ = fifoOverflows;
  writeIdentity();
}

void Service::setDiscardedChunks(uint32_t discardedChunks) {
  if (discardedChunks == discardedChunks_) return;
  discardedChunks_ = discardedChunks;
  writeIdentity();
}

void Service::notifyChunk(const char* json, size_t len, uint32_t chunkIndex) {
  // protocol/gatt-binding.md record-data framing: the header
  // "#<chunkIndex>|<totalLen>|" shares the first fragment with the first
  // payload bytes; later fragments are raw continuation bytes. A chunk with
  // totalLen 0 is the terminal transfer marker.
  if (!recordsChar_.subscribed()) return;

  char fragment[kFragmentBytes + 1];
  int hlen = snprintf(fragment, sizeof fragment, "#%lu|%lu|",
                      (unsigned long)chunkIndex, (unsigned long)len);
  if (hlen <= 0 || size_t(hlen) >= kFragmentBytes) return;

  // First fragment: header + as many payload bytes as fit (<= 20 bytes,
  // the minimum ATT payload).
  size_t offset = 0;
  size_t firstPayload = kFragmentBytes - size_t(hlen);
  if (firstPayload > len) firstPayload = len;
  memcpy(fragment + hlen, json, firstPayload);
  // ArduinoBLE 2.1.1: writeValue() on a BLENotify characteristic with the
  // CCCD enabled sends the notification (no separate notify() call).
  recordsChar_.writeValue(static_cast<const void*>(fragment),
                          size_t(hlen) + firstPayload);
  offset = firstPayload;

  // Subsequent fragments: raw continuation bytes.
  while (offset < len) {
    size_t take = len - offset;
    if (take > kFragmentBytes) take = kFragmentBytes;
    recordsChar_.writeValue(static_cast<const void*>(json + offset),
                            int(take));
    offset += take;
  }

  // NOTE: a large chunk notifies from loop() for the whole blast; the
  // capture FIFO can overrun while the loop is busy here (counted as
  // fifoOverflows in identity). Post-session bulk sync (OpenSpec task 2.4)
  // is the fix — sync while capture is stopped.
}

}  // namespace ble
