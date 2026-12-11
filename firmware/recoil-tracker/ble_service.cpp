#include "ble_service.h"

#include <string.h>

#include "contract_framing.h"

namespace ble {

namespace {

// Minimal JSON field extraction for control/session payloads (the contract
// fixes key names, so a strstr scan is sufficient — no full parser needed
// on the write path).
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

bool Service::begin(const char* firmwareVersion, const char* sessionId) {
  char identity[160];
  snprintf(identity, sizeof identity,
           "{\"firmwareVersion\":\"%s\",\"contractVersion\":%u,"
           "\"labelEnumVersion\":%u}",
           firmwareVersion, unsigned(contract::kContractVersion),
           unsigned(contract::kLabelEnumVersion));
  identityChar_.writeValue(identity);

  setSessionRecord(sessionId);

  service_.addCharacteristic(identityChar_);
  service_.addCharacteristic(sessionChar_);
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
      out.type = ControlCommand::Type::Resume;
      return parseInt(json, "chunkIndex", out.chunkIndex);
    }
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

void Service::setSessionRecord(const char* sessionId) {
  char record[192];
  snprintf(record, sizeof record,
           "{\"sessionId\":\"%s\",\"phoneClockAnchor\":"
           "{\"offsetMs\":0,\"driftMsPerMinute\":0.0}}",
           sessionId);
  sessionChar_.writeValue(record);
}

void Service::notifyChunk(const char* json, size_t len, uint32_t chunkIndex) {
  // Transport framing (GATT layer, not part of the contract JSON): first
  // notify is "#<chunkIndex>|<totalLength>", then raw slices in order.
  char header[24];
  int hlen = snprintf(header, sizeof header, "#%lu|%lu", (unsigned long)chunkIndex,
                      (unsigned long)len);
  if (hlen <= 0) return;
  // ArduinoBLE 2.1.1: writeValue() on a BLENotify characteristic with the
  // CCCD enabled sends the notification (no separate notify() call).
  recordsChar_.writeValue(static_cast<const void*>(header), hlen);

  size_t offset = 0;
  while (offset < len) {
    size_t take = len - offset;
    if (take > kSliceBytes) take = kSliceBytes;
    recordsChar_.writeValue(static_cast<const void*>(json + offset), int(take));
    offset += take;
  }
}

}  // namespace ble
