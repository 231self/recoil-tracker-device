// Sample sanitization between capture and segmentation/framing.
//
// Live testing showed that FIFO overflow under violent motion can produce
// garbage samples; a non-finite value must NEVER reach contract framing
// (an unformattable value aborts the chunk — see contract_framing), and
// out-of-range values must be clamped to the configured sensor range.
//
// Pure C++ (no Arduino dependencies) so the host regression tests in
// firmware/host-tests/ can exercise it directly.
#ifndef RECOIL_TRACKER_SAMPLE_SANITIZER_H
#define RECOIL_TRACKER_SAMPLE_SANITIZER_H

#include <stdint.h>

namespace capture {

// Per-axis saturation/clamp flags (Sample::satFlags bits): set when a
// component is within ~2.5% of the range limit or was clamped to it.
static constexpr uint8_t kSatAccelX = 1u << 0;
static constexpr uint8_t kSatAccelY = 1u << 1;
static constexpr uint8_t kSatAccelZ = 1u << 2;
static constexpr uint8_t kSatGyroX = 1u << 3;
static constexpr uint8_t kSatGyroY = 1u << 4;
static constexpr uint8_t kSatGyroZ = 1u << 5;

// SI limits of the configured BMI270 ranges: accel +/-16 g (magazine
// baseplate mount needs headroom for live-fire shocks; +/-4 g clipped),
// gyro +/-2000 dps — see TrackerImu::configure_sensor.
struct SanitizeLimits {
  float accelMps2 = 156.9064f;  // 16 g * 9.80665 m/s^2 per g
  float gyroRadS = 34.906585f;  // 2000 deg/s expressed in rad/s
};

// Rejects the sample (returns false) if ANY component is NaN/Inf — the
// caller must drop it entirely (never zero-fill, never forward). Finite
// out-of-range components are clamped to +-limits; in-range samples are
// untouched (bitwise identical). Timestamps are not handled here:
// sanitization never reorders the time grid — ImuCapture's monotonic
// clamp owns that, and a dropped sample simply leaves a sub-millisecond
// hole (the >4 ms gap counter still reports real losses).
//
// satFlags may be nullptr; otherwise kSat* bits are OR'd in for components
// that were clamped.
bool sanitizeSample(float accelMps2[3], float gyroRadS[3],
                    const SanitizeLimits& limits, uint8_t* satFlags);

// Monotonic timestamp grid for sample stamps (pure, host-testable).
// stamp() never returns a value below the previous one — the guarantee
// segmentation's unsigned gap check relies on.
struct StampGrid {
  uint32_t lastMs = 0;
  bool have = false;

  uint32_t stamp(uint32_t rawMs);
};

// Discrete capture data-loss detection (pure, host-testable). Counts
// samples that were PRODUCED but never DELIVERED: the observed timeline
// is compared against the 1600 Hz production timeline, and when the
// deficit reaches thresholdSamples one loss event is declared and the
// baseline resynchronizes.
//
// The threshold must exceed any RECOVERABLE backlog: the BMI270 FIFO
// holds at most ~170 sample pairs (~106 ms at 1600 Hz), and queued
// backlog is delivered shortly after a drain stall — firmware uses 200
// samples (125 ms), so drain jitter and buffered backlog NEVER count;
// only samples overwritten before delivery (real FIFO overrun) do.
// Events are discrete and sparse: at rest the counter reads 0 forever.
struct LossDetector {
  bool anchored = false;
  uint32_t anchorMs = 0;
  uint32_t received = 0;
  uint32_t events = 0;

  // Observe one delivered sample stamped monotonicMs (StampGrid output).
  // Returns true when this sample declares a loss event.
  bool observe(uint32_t monotonicMs, uint32_t thresholdSamples);
  void reset();  // session start (a boot starts a session)
};

}  // namespace capture

#endif  // RECOIL_TRACKER_SAMPLE_SANITIZER_H
