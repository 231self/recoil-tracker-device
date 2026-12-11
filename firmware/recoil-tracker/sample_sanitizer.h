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

// SI limits of the configured BMI270 ranges: accel +/-4 g, gyro
// +/-2000 dps (the chip can do +/-8 g, but this firmware configures +/-4 g
// — see TrackerImu::configure_sensor).
struct SanitizeLimits {
  float accelMps2 = 39.2266f;   // 4 g * 9.80665 m/s^2 per g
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
// segmentation's unsigned gap check relies on — and counts forward jumps
// beyond maxGapMs (real sample losses) into *gapCount.
struct StampGrid {
  uint32_t lastMs = 0;
  bool have = false;

  uint32_t stamp(uint32_t rawMs, uint32_t maxGapMs, uint32_t* gapCount);
};

}  // namespace capture

#endif  // RECOIL_TRACKER_SAMPLE_SANITIZER_H
