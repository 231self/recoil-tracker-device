#include "sample_sanitizer.h"

#include <math.h>

namespace capture {

namespace {

// Clamps one component to +-limit; sets the axis flag bit when clamped.
void clampComponent(float& value, float limit, uint8_t axisFlag,
                    uint8_t* satFlags) {
  if (value > limit) {
    value = limit;
    if (satFlags) *satFlags |= axisFlag;
  } else if (value < -limit) {
    value = -limit;
    if (satFlags) *satFlags |= axisFlag;
  }
}

}  // namespace

bool sanitizeSample(float accelMps2[3], float gyroRadS[3],
                    const SanitizeLimits& limits, uint8_t* satFlags) {
  // Layer 1: reject non-finite samples outright. A NaN/Inf anywhere means
  // the reading is garbage (FIFO corruption) — drop the whole sample so
  // framing only ever sees formattable values.
  for (int i = 0; i < 3; i++) {
    if (!isfinite(accelMps2[i]) || !isfinite(gyroRadS[i])) {
      return false;
    }
  }

  // Layer 2: clamp finite out-of-range values to the configured sensor
  // range (garbage magnitudes become boundary values, flagged as sat).
  for (int i = 0; i < 3; i++) {
    clampComponent(accelMps2[i], limits.accelMps2,
                   uint8_t(kSatAccelX << i), satFlags);
    clampComponent(gyroRadS[i], limits.gyroRadS, uint8_t(kSatGyroX << i),
                   satFlags);
  }
  return true;
}

uint32_t StampGrid::stamp(uint32_t rawMs, uint32_t maxGapMs,
                          uint32_t* gapCount) {
  if (have && rawMs > lastMs + maxGapMs && gapCount != nullptr) {
    (*gapCount)++;  // forward jump: samples were lost before this one
  }
  uint32_t out = rawMs;
  if (have && out < lastMs) {
    out = lastMs;  // never go backwards (drain reordering / re-anchoring)
  }
  lastMs = out;
  have = true;
  return out;
}

}  // namespace capture
