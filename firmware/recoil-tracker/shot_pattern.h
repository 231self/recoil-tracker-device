// Multi-phase shot detector (pure C++, host-testable).
//
// A shot is not a single acceleration peak. For a pistol with the sensor
// under the magazine base plate the mechanical sequence is:
//   1. optional pre-shot trigger motion (small lateral/pitch disturbance),
//   2. firing impulse: rearward frame acceleration + muzzle-flip rotation,
//   3. slide reaches the rear stop (expected ~10 ms after the shot impulse),
//   4. recoil spring returns the slide to battery (~28 ms half-cycle),
//   5. optional next-round feed/chamber bump just after the slide closes.
//
// Timing windows come from the G45 analytic model (shot_model.*); phases
// 2-4 must all occur in order and inside their windows before a segment is
// labelled recoil. Phase 1 and 5 are recorded as optional features.
#ifndef RECOIL_TRACKER_SHOT_PATTERN_H
#define RECOIL_TRACKER_SHOT_PATTERN_H

#include <stddef.h>
#include <stdint.h>

namespace shot {

struct DetectorConfig {
  // Sensor axes (provisional until the magazine-baseplate orientation is
  // verified; defaults follow the existing bore-frame convention).
  int8_t rearwardAxis = 0;
  int8_t lateralAxis = 1;
  int8_t pitchAxis = 1;

  // Candidate firing-impulse minima. Shaking can pass these; phases 3-4
  // are what confirm a shot.
  float minShotAccelMps2 = 20.0f;
  float minShotPitchRadS = 2.0f;

  // Slide-impact detection: local peak on the rearward axis inside each
  // model-predicted window relative to the shot onset (milliseconds).
  float minImpactAccelMps2 = 6.0f;
  float minImpactFractionOfShot = 0.12f;
  float rearWindowStartMs = 4.0f;
  float rearWindowEndMs = 18.0f;
  float returnWindowStartMs = 19.0f;
  float returnWindowEndMs = 45.0f;
  float minImpactSeparationMs = 5.0f;

  // Optional next-round feed bump after the slide returns.
  float minFeedAccelMps2 = 4.0f;
  float feedWindowMs = 15.0f;

  // Optional trigger-pull precursor before the shot (small lateral motion
  // or rotation); never required to confirm a shot.
  float minTriggerLateralMps2 = 3.0f;
  float minTriggerPitchRadS = 0.5f;

  // A timestamp hole larger than this inside the shot cycle invalidates it.
  float maxSampleGapMs = 4.0f;
};

struct PatternResult {
  bool confirmed = false;
  bool triggerPhase = false;
  bool shotPhase = false;
  bool slideRearImpact = false;
  bool slideReturn = false;
  bool feedPhase = false;

  // Times are milliseconds from the firing-impulse onset.
  float rearImpactMs = -1.0f;
  float returnMs = -1.0f;
  float feedMs = -1.0f;
  float shotPeakAccelMps2 = 0.0f;
  float shotPitchPeakRadS = 0.0f;
  float rearPeakAccelMps2 = 0.0f;
  float returnPeakAccelMps2 = 0.0f;
};

/** G45 profile timing windows derived from shot_model.predictSlide(). */
DetectorConfig g45DetectorConfig();

/**
 * Analyze one buffered segment window (flat interleaved accel/gyro arrays,
 * 3 floats per sample, sample timestamps in ms) and classify the shot
 * phases. Does not modify inputs.
 */
PatternResult analyzePattern(const float* accel, const float* gyro,
                             const uint32_t* timestampsMs, size_t sampleCount,
                             const DetectorConfig& config);

/** Result for an empty buffer (kept for callers/tests). */
PatternResult noPattern();

}  // namespace shot

#endif  // RECOIL_TRACKER_SHOT_PATTERN_H
