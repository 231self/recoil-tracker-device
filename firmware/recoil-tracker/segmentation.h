// Onset detection: turns raw capture samples into labeled contract
// SegmentRecords.
//
// Onset triggers (OpenSpec task 2.2 remainder): the rearward-accel
// trigger plus the multi-axis triggers (lateral, vertical, yaw, pitch) in
// the bore frame — all share the same open/close rules (streak of
// minOnsetSamples to open, drop below the trigger's exit threshold into
// the postContextSamples window to close, timestamp-gap and window-cap
// aborts). The labels stay exactly as before:
//   recoil  — rearward-axis accel peak + muzzle-flip gyro signature
//   unknown — anything else (an onset without the full signature)
// The onset trigger never changes the label. The non-recoil movement
// classes (tremor, trigger-press, rack, mag-change, holster, bump) are
// still OpenSpec task 2.2 tuning.
// Segment ids are s0, s1, ... per session; algorithmVersion travels on
// every record (provenance, sync-contract spec).
#ifndef RECOIL_TRACKER_SEGMENTATION_H
#define RECOIL_TRACKER_SEGMENTATION_H

#include <stddef.h>
#include <stdint.h>

#include "contract_framing.h"
#include "imu_capture.h"
#include "shot_pattern.h"

namespace capture {

struct SegmenterConfig {
  // Candidate event-opening thresholds (still provisional): 3 g rearward
  // onset, 1 g release. The recoil/unknown label is decided by the
  // multi-phase shot pattern analyzer (shotDetector below), not by a
  // single peak pair.
  float rearwardAccelThresholdMps2 = 29.4f;
  float exitAccelThresholdMps2 = 9.81f;
  float flipGyroThresholdRadS = 3.5f;
  uint16_t minOnsetSamples = 4;        // ~2.5 ms above onset threshold
  uint16_t postContextSamples = 96;    // 60 ms after release @1600 Hz
  // Rearward axis in the bore frame (-X toward the shooter; fabsf makes
  // the sign irrelevant). Was 1 (a placeholder that predates the bore-frame
  // spec) — that value collided with the spec's Y = lateral axis and would
  // have made the lateral trigger unreachable, so the default now follows
  // the housing-spec frame. Still provisional until the bore-frame
  // calibration routine (OpenSpec task 2.5) fixes the alignment.
  int8_t rearwardAxis = 0;
  int32_t algorithmVersion = 1;

  // Multi-axis motion triggers (OpenSpec task 2.2 remainder), thresholds
  // in protocol SI units, axis indices in the housing-spec bore frame
  // (+X toward the muzzle, Y lateral, Z up when the pistol is level).
  // Sign conventions follow the spec text literally:
  //   lateral  |aY| > 4 g          spec writes "+/-4 g"  -> symmetric
  //   vertical  aZ < -3 g          spec writes "< -3 g"  -> sign-strict:
  //                                Z is up, so only a DOWNWARD impulse
  //                                opens this trigger (a +Z spike must not)
  //   yaw      |wZ| > 600 deg/s    spec writes "+/-"     -> symmetric
  //   pitch    |wY| > 450 deg/s    spec writes "+/-"     -> symmetric
  // The lateral threshold is 4 g (provisional); the capture range is now
  // +-16 g so real live-fire shocks are no longer clipped at 4 g.
  float lateralAccelThresholdMps2 = 39.2f;   // 4 g (4 * 9.8)
  float verticalAccelThresholdMps2 = 29.4f;  // 3 g (3 * 9.8), fires on -Z
  float yawRateThresholdRadS = 10.472f;      // 600 deg/s
  float pitchRateThresholdRadS = 7.854f;     // 450 deg/s
  // Multi-phase shot detector timing from the G45/120 gr model
  // (shot_pattern.h). A segment is Recoil only when trigger/motion +
  // firing impulse + slide rear impact + slide return all fit.
  shot::DetectorConfig shotDetector = shot::g45DetectorConfig();
  // Release threshold for the rate triggers (accel triggers use
  // exitAccelThresholdMps2): an event closes once the opening rate falls
  // below this — between the rest noise floor and the onset threshold.
  float exitGyroThresholdRadS = 1.75f;       // ~100 deg/s
  // Axis indices for the new triggers — provisional like rearwardAxis:
  // the samples are still board-frame until task 2.5 calibration.
  int8_t lateralAxis = 1;    // bore-frame Y (lateral)
  int8_t verticalAxis = 2;   // bore-frame Z (up)
  int8_t yawRateAxis = 2;    // yaw = rotation about Z
  int8_t pitchRateAxis = 1;  // pitch = rotation about Y
};

// Which threshold opened an event. Recorded for observability only
// (heartbeat trigger= field): the label never depends on it.
enum class Trigger : uint8_t { None, Rearward, Lateral, Vertical, Yaw, Pitch };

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
  uint32_t shotConfirmations() const { return confirmedShots_; }
  const shot::PatternResult& lastPattern() const { return lastPattern_; }

  // Heartbeat spelling of the trigger that opened the event in flight
  // (else the last emitted one): "axis" for any accelerometer-axis onset
  // (rearward/lateral/vertical), "yaw"/"pitch" for the rate triggers,
  // "none" before the first event.
  const char* lastTriggerName() const;

 private:
  // Highest-priority trigger crossed by this sample (None if none).
  Trigger evalTrigger(const ImuCapture::Sample& sample) const;
  // Opening signal of a trigger (>= 0), and its release threshold.
  float triggerSignal(const ImuCapture::Sample& sample, Trigger trigger) const;
  float triggerExitThreshold(Trigger trigger) const;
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
  Trigger onsetKind_ = Trigger::None;  // trigger owning the open streak
  Trigger trigger_ = Trigger::None;    // in-flight (else last) event trigger
  uint16_t postRemaining_ = 0;
  float peakAccelAbs_ = 0.0f;
  float peakGyroAbs_ = 0.0f;
  uint32_t lastSampleMs_ = 0;
  bool haveLastSample_ = false;

  uint32_t seq_ = 0;  // next segment id suffix (s<seq>)
  uint32_t emitted_ = 0;
  uint32_t confirmedShots_ = 0;
  shot::PatternResult lastPattern_ = shot::noPattern();
};

}  // namespace capture

#endif  // RECOIL_TRACKER_SEGMENTATION_H
