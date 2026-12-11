// Segmentation stub: onset detection placeholder that turns raw capture
// samples into labeled contract SegmentRecords.
//
// Real tuning (thresholds, directional priors, non-recoil classes) is
// OpenSpec task 2.2 — later. This stub implements the class structure and
// the two labels the skeleton can honestly produce:
//   recoil  — rearward-accel onset + muzzle-flip gyro signature
//   unknown — an onset that lacks the flip signature (fallback)
// Segment ids are s0, s1, ... per session; algorithmVersion travels on
// every record (provenance, sync-contract spec).
#ifndef RECOIL_TRACKER_SEGMENTATION_H
#define RECOIL_TRACKER_SEGMENTATION_H

#include <stddef.h>
#include <stdint.h>

#include "contract_framing.h"
#include "imu_capture.h"

namespace capture {

struct SegmenterConfig {
  // Placeholder thresholds (untuned — task 2.2): 3 g rearward onset,
  // 1 g release, 3.5 rad/s flip signature.
  float rearwardAccelThresholdMps2 = 29.4f;
  float exitAccelThresholdMps2 = 9.81f;
  float flipGyroThresholdRadS = 3.5f;
  uint16_t minOnsetSamples = 4;        // ~2.5 ms above onset threshold
  uint16_t postContextSamples = 96;    // 60 ms after release @1600 Hz
  // Rearward axis in the board frame — placeholder until the bore-frame
  // calibration routine (OpenSpec task 2.5) fixes the alignment.
  int8_t rearwardAxis = 1;
  int32_t algorithmVersion = 1;
};

// Feeds samples from ImuCapture and emits completed segments. One segment
// is emitted per detected onset; the sample store stays valid until the
// next event begins, so the caller must serialize the record immediately
// (single-threaded loop context).
class Segmenter {
 public:
  static constexpr size_t kMaxSegmentSamples = 256;  // window hard cap
  static constexpr size_t kPreContextSamples = 96;   // 60 ms @1600 Hz

  void reset(const SegmenterConfig& config);

  // Returns true when out holds a completed segment (valid until the next
  // event starts). tStartMs/tEndMs come from sample timestamps (ms since
  // session start).
  bool push(const ImuCapture::Sample& sample, contract::SegmentRecord& out);

  uint32_t segmentsEmitted() const { return emitted_; }

 private:
  enum class State : uint8_t { Idle, InEvent, PostContext };

  void beginEvent(const ImuCapture::Sample& sample);
  void appendToStore(const ImuCapture::Sample& sample);
  contract::SegmentRecord closeEvent(uint32_t nowMs);
  void pushPre(const ImuCapture::Sample& sample);

  SegmenterConfig config_{};
  State state_ = State::Idle;

  // Rolling pre-context ring (oldest -> newest by index).
  ImuCapture::Sample pre_[kPreContextSamples];
  size_t preCount_ = 0;
  size_t preHead_ = 0;

  // Completed-event sample store.
  float storeAccel_[kMaxSegmentSamples * 3];
  float storeGyro_[kMaxSegmentSamples * 3];
  uint32_t storeT_[kMaxSegmentSamples];
  size_t storeCount_ = 0;

  // Event tracking.
  uint16_t onsetStreak_ = 0;
  uint16_t postRemaining_ = 0;
  float peakAccelAbs_ = 0.0f;
  float peakGyroAbs_ = 0.0f;
  uint32_t lastSampleMs_ = 0;
  bool haveLastSample_ = false;

  uint32_t seq_ = 0;  // next segment id suffix (s<seq>)
  uint32_t emitted_ = 0;
};

}  // namespace capture

#endif  // RECOIL_TRACKER_SEGMENTATION_H
