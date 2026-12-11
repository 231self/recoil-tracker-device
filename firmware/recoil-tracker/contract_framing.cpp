#include "contract_framing.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sha256.h"

namespace contract {

namespace {

// Bounded forward writer: never writes past cap (room for the final NUL).
struct Writer {
  char* buf;
  size_t cap;
  size_t len;
  bool ok;
  // When non-null, bytes are fed to this SHA-256 context instead of buf
  // (session record-summary accumulation; no buffer overflow possible).
  rt::Sha256* hash;

  void put(char c) {
    if (!ok) return;
    if (hash) {
      uint8_t b = static_cast<uint8_t>(c);
      hash->update(&b, 1);
      len++;
      return;
    }
    if (len + 1 >= cap) {
      ok = false;
      return;
    }
    buf[len++] = c;
  }

  void puts(const char* s) {
    while (*s) put(*s++);
  }

  void putInt(int32_t v) {
    char tmp[16];
    snprintf(tmp, sizeof tmp, "%d", v);
    puts(tmp);
  }
};

// JSON string content escaping. Contract ids/labels are [A-Za-z0-9_-] so
// only the mandatory escapes appear in practice; full control-char escaping
// keeps the writer correct for any input.
void putJsonString(Writer& w, const char* s) {
  w.put('"');
  for (const unsigned char* p = reinterpret_cast<const unsigned char*>(s); *p;
       p++) {
    unsigned char c = *p;
    if (c == '"' || c == '\\') {
      w.put('\\');
      w.put(char(c));
    } else if (c < 0x20) {
      char tmp[8];
      snprintf(tmp, sizeof tmp, "\\u%04x", c);
      w.puts(tmp);
    } else {
      w.put(char(c));
    }
  }
  w.put('"');
}

// Formats v first and only then writes it: a value that cannot be
// formatted (NaN/Inf) aborts the writer BEFORE any separator for it is
// emitted, so a failed serialization can never leave an empty slot (",,")
// in the buffer — and the caller discards the whole chunk (returns -1).
bool putFloat(Writer& w, float v) {
  char tmp[40];
  if (!formatCanonicalFloat(v, tmp, sizeof tmp)) {
    w.ok = false;
    return false;
  }
  w.puts(tmp);
  return true;
}

void putSamples(Writer& w, const ImuSamples& s) {
  w.put('{');
  w.puts("\"sampleRateHz\":");
  if (!putFloat(w, s.sampleRateHz)) return;
  size_t accelLen = s.sampleCount * 3;
  w.puts(",\"accel\":[");
  for (size_t i = 0; i < accelLen; i++) {
    char num[40];
    if (!formatCanonicalFloat(s.accel[i], num, sizeof num)) {
      w.ok = false;
      return;  // abort array + chunk; no separator written for this value
    }
    if (i) w.put(',');
    w.puts(num);
  }
  w.puts("],\"gyro\":[");
  for (size_t i = 0; i < accelLen; i++) {
    char num[40];
    if (!formatCanonicalFloat(s.gyro[i], num, sizeof num)) {
      w.ok = false;
      return;
    }
    if (i) w.put(',');
    w.puts(num);
  }
  w.put(']');
  w.put('}');
}

void putSegment(Writer& w, const SegmentRecord& s) {
  // Declaration order fixed by sync-contract.schema.json.
  w.put('{');
  w.puts("\"segmentId\":");
  putJsonString(w, s.segmentId);
  w.puts(",\"label\":");
  putJsonString(w, labelWireName(s.label));
  w.puts(",\"tStartMs\":");
  w.putInt(s.tStartMs);
  w.puts(",\"tEndMs\":");
  w.putInt(s.tEndMs);
  w.puts(",\"algorithmVersion\":");
  w.putInt(s.algorithmVersion);
  w.puts(",\"samples\":");
  putSamples(w, s.samples);
  w.put('}');
}

}  // namespace

const char* labelWireName(Label label) {
  static const char* kNames[kLabelCount] = {
      "recoil",        "tremor",       "trigger-press", "rack",
      "mag-change",    "holster",      "bump",          "unknown"};
  size_t index = static_cast<size_t>(label);
  if (index >= kLabelCount) index = static_cast<size_t>(Label::Unknown);
  return kNames[index];
}

bool formatCanonicalFloat(float value, char* out, size_t cap) {
  if (!out || cap < 8 || !isfinite(value)) return false;

  bool negative = signbit(value);
  float magnitude = fabsf(value);
  if (magnitude == 0.0f) {
    const char* zero = negative ? "-0.0" : "0.0";
    if (strlen(zero) + 1 > cap) return false;
    strcpy(out, zero);
    return true;
  }

  // Shortest round-trip decimal: smallest precision whose %.<p>e form
  // parses back to the exact same float (Java's Float.toString contract).
  char sci[48];
  bool found = false;
  for (int p = 0; p <= 9; p++) {
    snprintf(sci, sizeof sci, "%.*e", p, magnitude);
    if (strtof(sci, nullptr) == magnitude) {
      found = true;
      break;
    }
  }
  if (!found) return false;

  // Parse "<d>[.<digits>]e<sign><exp>" from %e output.
  char digits[16];
  size_t nd = 0;
  const char* ePos = strchr(sci, 'e');
  if (!ePos) return false;
  for (const char* p = sci; p != ePos && nd + 1 < sizeof digits; p++) {
    if (*p != '.') digits[nd++] = *p;
  }
  int exponent = atoi(ePos + 1);
  // Defensive: the shortest form has no fractional trailing zeros; strip
  // any (value-preserving) so layout matches Java's digit string.
  while (nd > 1 && digits[nd - 1] == '0') nd--;
  digits[nd] = '\0';

  // Build into a scratch buffer, then copy (out may alias nothing here).
  char tmp[48];
  size_t n = 0;
  auto emit = [&](char c) {
    if (n + 1 < sizeof tmp) tmp[n++] = c;
  };
  if (negative) emit('-');

  if (exponent >= -3 && exponent <= 6) {
    if (exponent < 0) {
      emit('0');
      emit('.');
      for (int i = 0; i < -exponent - 1; i++) emit('0');
      for (size_t i = 0; i < nd; i++) emit(digits[i]);
    } else if (nd <= size_t(exponent) + 1) {
      for (size_t i = 0; i < nd; i++) emit(digits[i]);
      for (size_t i = nd; i < size_t(exponent) + 1; i++) emit('0');
      emit('.');
      emit('0');
    } else {
      for (size_t i = 0; i <= size_t(exponent); i++) emit(digits[i]);
      emit('.');
      for (size_t i = size_t(exponent) + 1; i < nd; i++) emit(digits[i]);
    }
  } else {
    emit(digits[0]);
    if (nd > 1) {
      emit('.');
      for (size_t i = 1; i < nd; i++) emit(digits[i]);
    } else {
      emit('.');
      emit('0');
    }
    emit('E');
    if (exponent < 0) {
      emit('-');
      int a = -exponent;
      char digitsExp[8];
      int m = snprintf(digitsExp, sizeof digitsExp, "%d", a);
      for (int i = 0; i < m; i++) emit(digitsExp[i]);
    } else {
      char digitsExp[8];
      int m = snprintf(digitsExp, sizeof digitsExp, "%d", exponent);
      for (int i = 0; i < m; i++) emit(digitsExp[i]);
    }
  }
  tmp[n] = '\0';
  if (n + 1 > cap) return false;
  memcpy(out, tmp, n + 1);
  return true;
}

int serializeSegments(const SegmentRecord* segments, size_t count, char* out,
                      size_t cap) {
  if (!out || cap < 2) return -1;
  if (count > 0 && !segments) return -1;
  Writer w{out, cap, 0, true, nullptr};
  w.put('[');
  for (size_t i = 0; i < count; i++) {
    if (i) w.put(',');
    putSegment(w, segments[i]);
  }
  w.put(']');
  if (!w.ok) return -1;
  out[w.len] = '\0';
  return int(w.len);
}

void updateSessionRecordHash(rt::Sha256& ctx, const SegmentRecord& segment) {
  Writer w{nullptr, 0, 0, true, &ctx};
  putSegment(w, segment);
}

void contentHashOf(const char* canonicalSegments, size_t len, char outHex[65]) {
  rt::sha256Hex(reinterpret_cast<const uint8_t*>(canonicalSegments), len,
                outHex);
}

int serializeChunk(const SyncChunk& chunk, char* out, size_t cap) {
  if (!out) return -1;

  // Envelope prefix: {"sessionId":"...","chunkIndex":N,"segments":
  char prefix[256];
  Writer p{prefix, sizeof prefix, 0, true, nullptr};
  p.put('{');
  p.puts("\"sessionId\":");
  putJsonString(p, chunk.sessionId);
  p.puts(",\"chunkIndex\":");
  p.putInt(chunk.chunkIndex);
  p.puts(",\"segments\":");
  if (!p.ok) return -1;
  if (cap <= p.len) return -1;  // guard size_t underflow in cap - p.len

  int segLen = serializeSegments(chunk.segments, chunk.segmentCount,
                                 out + p.len, cap - p.len);
  if (segLen < 0) return -1;
  size_t total = p.len + size_t(segLen);

  char hash[65];
  contentHashOf(out + p.len, size_t(segLen), hash);

  // Envelope suffix: ,"recordCount":N,"contentHash":"..."}
  char suffix[128];
  int slen = snprintf(suffix, sizeof suffix, ",\"recordCount\":%u,\"contentHash\":\"%s\"}",
                      unsigned(chunk.segmentCount), hash);
  if (slen < 0 || size_t(slen) >= sizeof suffix) return -1;
  if (total + size_t(slen) + 1 > cap) return -1;

  memcpy(out, prefix, p.len);
  memcpy(out + total, suffix, size_t(slen));
  total += size_t(slen);
  out[total] = '\0';
  return int(total);
}

}  // namespace contract
