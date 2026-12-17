#include "shot_pattern.h"

#include <math.h>

#include "shot_model.h"

namespace shot {

namespace {
float absf(float v) { return v < 0.0f ? -v : v; }

}  // namespace

DetectorConfig g45DetectorConfig() {
  const FirearmProfile gun = glock45Profile();
  const CartridgeProfile ammo = cartridge120Gr9mm();
  const SlidePrediction p = predictSlide(gun, ammo);

  DetectorConfig c{};
  // Rear impact is predicted at ~10.1 ms; allow the minimum-energy window
  // and a margin for friction/fit variation.
  c.rearWindowStartMs = p.rearImpactMs * 0.45f;
  c.rearWindowEndMs = p.rearImpactMs + 7.0f;
  // Slide return to battery predicted at the ~27.9 ms half-cycle; allow
  // impact dwell and spring/fit spread.
  c.returnWindowStartMs = p.halfCycleMs * 0.68f;
  c.returnWindowEndMs = p.halfCycleMs + 16.0f;
  if (c.returnWindowStartMs < c.rearWindowEndMs + 1.0f) {
    c.returnWindowStartMs = c.rearWindowEndMs + 1.0f;
  }
  return c;
}

PatternResult noPattern() { return PatternResult{}; }

PatternResult analyzePattern(const float* accel, const float* gyro,
                             const uint32_t* timestampsMs, size_t sampleCount,
                             const DetectorConfig& config) {
  PatternResult out{};
  if (accel == nullptr || gyro == nullptr || timestampsMs == nullptr ||
      sampleCount < 2) {
    return out;
  }

  const int ra = config.rearwardAxis;
  const int la = config.lateralAxis;
  const int pa = config.pitchAxis;
  if (ra < 0 || ra > 2 || la < 0 || la > 2 || pa < 0 || pa > 2) return out;

  // 1. Find the first firing-impulse crossing. A pre-shot trigger movement
  //    sits below minShotAccelMps2 and is inspected separately below.
  size_t onset = sampleCount;
  for (size_t i = 0; i < sampleCount; i++) {
    if (absf(accel[3 * i + ra]) >= config.minShotAccelMps2) {
      onset = i;
      break;
    }
  }
  if (onset == sampleCount) return out;

  const uint32_t t0 = timestampsMs[onset];

  // Optional pre-shot trigger phase: small lateral movement or rotation in
  // the pre-context before the firing impulse.
  for (size_t i = 0; i < onset; i++) {
    if (absf(accel[3 * i + la]) >= config.minTriggerLateralMps2 ||
        absf(gyro[3 * i + pa]) >= config.minTriggerPitchRadS) {
      out.triggerPhase = true;
      break;
    }
  }

  // Firing-impulse peak inside the next 6 ms, and pitch rotation around it.
  float shotPeak = 0.0f;
  for (size_t i = onset; i < sampleCount; i++) {
    if (float(timestampsMs[i] - t0) > 6.0f) break;
    const float a = absf(accel[3 * i + ra]);
    if (a > shotPeak) shotPeak = a;
  }
  float pitchPeak = 0.0f;
  for (size_t i = onset; i < sampleCount; i++) {
    const float dt = float(int32_t(timestampsMs[i]) - int32_t(t0));
    if (dt < -2.0f) continue;
    if (dt > 10.0f) break;
    const float g = absf(gyro[3 * i + pa]);
    if (g > pitchPeak) pitchPeak = g;
  }
  out.shotPeakAccelMps2 = shotPeak;
  out.shotPitchPeakRadS = pitchPeak;
  if (shotPeak < config.minShotAccelMps2 ||
      pitchPeak < config.minShotPitchRadS) {
    return out;
  }
  out.shotPhase = true;
  // Measure cycle timing from the firing onset, not the peak sample.
  const uint32_t shotT = t0;

  // Reject timestamp holes inside the cycle windows (data loss can fake
  // or hide slide impacts).
  const float maxGap = config.maxSampleGapMs;
  for (size_t i = onset + 1; i < sampleCount; i++) {
    const float dt = float(timestampsMs[i] - timestampsMs[i - 1]);
    if (dt > maxGap) {
      const float rel = float(timestampsMs[i - 1] - shotT);
      if (rel < config.returnWindowEndMs) return PatternResult{};
    }
    if (float(timestampsMs[i] - shotT) > config.returnWindowEndMs + 1.0f) break;
  }

  // 2. Slide hits the rear stop inside the model-predicted window.
  float rearPeak = 0.0f;
  size_t rearIdx = sampleCount;
  for (size_t i = onset; i < sampleCount; i++) {
    const float rel = float(int32_t(timestampsMs[i]) - int32_t(shotT));
    if (rel < config.rearWindowStartMs) continue;
    if (rel > config.rearWindowEndMs) break;
    const float a = absf(accel[3 * i + ra]);
    if (a > rearPeak) {
      rearPeak = a;
      rearIdx = i;
    }
  }
  const float impactFloor =
      shotPeak * config.minImpactFractionOfShot > config.minImpactAccelMps2
          ? shotPeak * config.minImpactFractionOfShot
          : config.minImpactAccelMps2;
  out.rearPeakAccelMps2 = rearPeak;
  if (rearPeak >= impactFloor && rearIdx != sampleCount) {
    // A true slide impact is a separate shock: the signal must fall into a
    // quiet valley between the firing impulse and the slide reaching the
    // rear stop. A continuous shake plateau has no valley and is rejected.
    const float valleyFloor = impactFloor * 0.5f;
    bool valley = false;
    for (size_t i = onset + 1; i < rearIdx; i++) {
      if (absf(accel[3 * i + ra]) < valleyFloor) {
        valley = true;
        break;
      }
    }
    if (valley) {
      out.slideRearImpact = true;
      out.rearImpactMs = float(int32_t(timestampsMs[rearIdx]) - int32_t(shotT));
    }
  }

  // 3. Slide returns to battery after the rear impact.
  float retPeak = 0.0f;
  size_t retIdx = sampleCount;
  for (size_t i = onset; i < sampleCount; i++) {
    const float rel = float(int32_t(timestampsMs[i]) - int32_t(shotT));
    if (rel < config.returnWindowStartMs) continue;
    if (rel > config.returnWindowEndMs) break;
    if (out.slideRearImpact) {
      const float fromRear =
          float(int32_t(timestampsMs[i]) - int32_t(timestampsMs[rearIdx]));
      if (fromRear < config.minImpactSeparationMs) continue;
    }
    const float a = absf(accel[3 * i + ra]);
    if (a > retPeak) {
      retPeak = a;
      retIdx = i;
    }
  }
  out.returnPeakAccelMps2 = retPeak;
  if (out.slideRearImpact && retPeak >= impactFloor && retIdx != sampleCount &&
      retIdx > rearIdx) {
    const float valleyFloor = impactFloor * 0.5f;
    bool valley = false;
    for (size_t i = rearIdx + 1; i < retIdx; i++) {
      if (absf(accel[3 * i + ra]) < valleyFloor) {
        valley = true;
        break;
      }
    }
    if (!valley) return out;
    out.slideReturn = true;
    out.returnMs = float(int32_t(timestampsMs[retIdx]) - int32_t(shotT));

    // 4. Optional next-round feed/chamber bump after the slide closes.
    float feedPeak = 0.0f;
    size_t feedIdx = sampleCount;
    for (size_t i = retIdx + 1; i < sampleCount; i++) {
      const float rel = float(int32_t(timestampsMs[i]) - int32_t(timestampsMs[retIdx]));
      if (rel <= 0.0f) continue;
      if (rel > config.feedWindowMs) break;
      const float a = absf(accel[3 * i + ra]);
      if (a > feedPeak) {
        feedPeak = a;
        feedIdx = i;
      }
    }
    if (feedPeak >= config.minFeedAccelMps2 && feedIdx != sampleCount) {
      out.feedPhase = true;
      out.feedMs = float(int32_t(timestampsMs[feedIdx]) - int32_t(shotT));
    }
  }

  out.confirmed = out.shotPhase && out.slideRearImpact && out.slideReturn;
  return out;
}

}  // namespace shot
