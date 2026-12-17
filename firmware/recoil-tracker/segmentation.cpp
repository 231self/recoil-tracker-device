#include "segmentation.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace capture {

namespace {
// A timestamp gap beyond ~5 sample periods means samples were lost (ring
// overflow, stall): never stitch an event across a discontinuity.
constexpr uint32_t kMaxSampleGapMs = 4;

inline float maxAbs3(float a, float b, float c) {
  float m = fabsf(a) > fabsf(b) ? fabsf(a) : fabsf(b);
  return m > fabsf(c) ? m : fabsf(c);
}
}  // namespace

void Segmenter::reset(const SegmenterConfig& config) {
  config_ = config;
  if (config_.postContextSamples == 0) config_.postContextSamples = 1;
  state_ = State::Idle;
  preCount_ = preHead_ = 0;
  storeCount_ = 0;
  onsetStreak_ = 0;
  postRemaining_ = 0;
  peakAccelAbs_ = peakGyroAbs_ = 0.0f;
  onsetKind_ = Trigger::None;
  trigger_ = Trigger::None;
  haveLastSample_ = false;
  seq_ = 0;
  emitted_ = 0;
  confirmedShots_ = 0;
  lastPattern_ = shot::noPattern();
}

void Segmenter::pushPre(const ImuCapture::Sample& sample) {
  pre_[preHead_] = sample;
  preHead_ = (preHead_ + 1) % kPreContextSamples;
  if (preCount_ < kPreContextSamples) preCount_++;
}

void Segmenter::appendToStore(const ImuCapture::Sample& sample) {
  if (storeCount_ >= kMaxSegmentSamples) return;
  size_t base = storeCount_ * 3;
  for (int i = 0; i < 3; i++) {
    storeAccel_[base + i] = sample.accelMps2[i];
    storeGyro_[base + i] = sample.gyroRadS[i];
  }
  storeT_[storeCount_] = sample.tMs;
  storeCount_++;
}

void Segmenter::beginEvent(const ImuCapture::Sample& sample) {
  state_ = State::InEvent;
  storeCount_ = 0;
  peakAccelAbs_ = 0.0f;
  peakGyroAbs_ = 0.0f;

  // Seed the window with the rolling pre-context (oldest first).
  size_t start = (preHead_ + kPreContextSamples - preCount_) % kPreContextSamples;
  for (size_t i = 0; i < preCount_; i++) {
    appendToStore(pre_[(start + i) % kPreContextSamples]);
  }
  appendToStore(sample);
}

contract::SegmentRecord Segmenter::closeEvent(uint32_t nowMs) {
  contract::SegmentRecord seg;
  // segmentId must outlive serialization: static buffer reused per event
  // (single-threaded loop; caller serializes before the next close).
  static char idStore[16];
  snprintf(idStore, sizeof idStore, "s%lu", (unsigned long)seq_++);

  seg.segmentId = idStore;
  // Multi-phase shot classification: the event is Recoil only when the
  // firing impulse is followed by the model-predicted slide rear impact
  // and slide return to battery. Trigger pull and next-round feed are
  // recorded as optional phase features; shaking or other single shocks
  // stay Unknown. Legacy peak fields remain available for diagnostics.
  lastPattern_ = shot::analyzePattern(storeAccel_, storeGyro_, storeT_,
                                      storeCount_, config_.shotDetector);
  seg.label = lastPattern_.confirmed ? contract::Label::Recoil
                                     : contract::Label::Unknown;
  if (lastPattern_.confirmed) confirmedShots_++;
  seg.tStartMs = storeCount_ > 0 ? int32_t(storeT_[0]) : int32_t(nowMs);
  seg.tEndMs =
      storeCount_ > 0 ? int32_t(storeT_[storeCount_ - 1]) : int32_t(nowMs);
  if (seg.tEndMs < seg.tStartMs) seg.tEndMs = seg.tStartMs;
  seg.algorithmVersion = config_.algorithmVersion;
  seg.samples.sampleRateHz = ImuCapture::kSampleRateHz;
  seg.samples.accel = storeAccel_;
  seg.samples.gyro = storeGyro_;
  seg.samples.sampleCount = storeCount_;

  state_ = State::Idle;
  onsetStreak_ = 0;
  emitted_++;
  return seg;
}

Trigger Segmenter::evalTrigger(
    const ImuCapture::Sample& sample) const {
  // Priority order: the rearward trigger is checked first so a rearward
  // onset behaves exactly as before the multi-axis triggers landed.
  if (fabsf(sample.accelMps2[config_.rearwardAxis]) >=
      config_.rearwardAccelThresholdMps2) {
    return Trigger::Rearward;
  }
  // New triggers are strict inequalities, matching the spec's "> +/-4 g",
  // "< -3 g", "> +/-600", "> +/-450" wording (rearward keeps its
  // historical >=).
  if (fabsf(sample.accelMps2[config_.lateralAxis]) >
      config_.lateralAccelThresholdMps2) {
    return Trigger::Lateral;
  }
  if (sample.accelMps2[config_.verticalAxis] <
      -config_.verticalAccelThresholdMps2) {
    return Trigger::Vertical;  // Z up: sign-strict, downward only
  }
  if (fabsf(sample.gyroRadS[config_.yawRateAxis]) >
      config_.yawRateThresholdRadS) {
    return Trigger::Yaw;
  }
  if (fabsf(sample.gyroRadS[config_.pitchRateAxis]) >
      config_.pitchRateThresholdRadS) {
    return Trigger::Pitch;
  }
  return Trigger::None;
}

float Segmenter::triggerSignal(const ImuCapture::Sample& sample,
                               Trigger trigger) const {
  switch (trigger) {
    case Trigger::Rearward:
      return fabsf(sample.accelMps2[config_.rearwardAxis]);
    case Trigger::Lateral:
      return fabsf(sample.accelMps2[config_.lateralAxis]);
    case Trigger::Vertical:
      // Downward magnitude (Z is up): a downward slam decays toward 0 as
      // accelZ rises through -exit, symmetric with the other triggers.
      return -sample.accelMps2[config_.verticalAxis];
    case Trigger::Yaw:
      return fabsf(sample.gyroRadS[config_.yawRateAxis]);
    case Trigger::Pitch:
      return fabsf(sample.gyroRadS[config_.pitchRateAxis]);
    case Trigger::None:
      break;
  }
  return 0.0f;
}

float Segmenter::triggerExitThreshold(Trigger trigger) const {
  switch (trigger) {
    case Trigger::Rearward:
    case Trigger::Lateral:
    case Trigger::Vertical:
      return config_.exitAccelThresholdMps2;
    case Trigger::Yaw:
    case Trigger::Pitch:
      return config_.exitGyroThresholdRadS;
    case Trigger::None:
      break;
  }
  return 0.0f;
}

const char* Segmenter::lastTriggerName() const {
  switch (trigger_) {
    case Trigger::Yaw:
      return "yaw";
    case Trigger::Pitch:
      return "pitch";
    case Trigger::Rearward:
    case Trigger::Lateral:
    case Trigger::Vertical:
      return "axis";  // any accelerometer-axis onset
    case Trigger::None:
      break;
  }
  return "none";
}

bool Segmenter::push(const ImuCapture::Sample& sample,
                     contract::SegmentRecord& out) {
  const int axis = config_.rearwardAxis;
  const float rearward = fabsf(sample.accelMps2[axis]);
  const float gyroAbs =
      maxAbs3(sample.gyroRadS[0], sample.gyroRadS[1], sample.gyroRadS[2]);

  bool gap = haveLastSample_ &&
             uint32_t(sample.tMs - lastSampleMs_) > kMaxSampleGapMs;
  lastSampleMs_ = sample.tMs;
  haveLastSample_ = true;

  switch (state_) {
    case State::Idle: {
      pushPre(sample);
      if (gap) {
        onsetStreak_ = 0;
        onsetKind_ = Trigger::None;
      }
      // Same open rule as the rearward path: minOnsetSamples consecutive
      // samples over the onset threshold. The streak belongs to ONE
      // trigger — a different trigger crossing restarts it at 1.
      const Trigger kind = evalTrigger(sample);
      if (kind == Trigger::None) {
        onsetStreak_ = 0;
        onsetKind_ = Trigger::None;
      } else if (kind == onsetKind_) {
        onsetStreak_++;
      } else {
        onsetKind_ = kind;
        onsetStreak_ = 1;
      }
      if (onsetStreak_ >= config_.minOnsetSamples) {
        trigger_ = onsetKind_;
        beginEvent(sample);
        peakAccelAbs_ = rearward;
        peakGyroAbs_ = gyroAbs;
      }
      return false;
    }

    case State::InEvent: {
      if (gap) {
        out = closeEvent(sample.tMs);
        return true;
      }
      appendToStore(sample);
      if (rearward > peakAccelAbs_) peakAccelAbs_ = rearward;
      if (gyroAbs > peakGyroAbs_) peakGyroAbs_ = gyroAbs;
      // Same close rule as the rearward path, evaluated on the signal of
      // the trigger that opened the event.
      if (triggerSignal(sample, trigger_) < triggerExitThreshold(trigger_)) {
        state_ = State::PostContext;
        postRemaining_ = config_.postContextSamples;
      } else if (storeCount_ >= kMaxSegmentSamples) {
        out = closeEvent(sample.tMs);
        return true;
      }
      return false;
    }

    case State::PostContext: {
      if (gap) {
        out = closeEvent(sample.tMs);
        return true;
      }
      appendToStore(sample);
      if (gyroAbs > peakGyroAbs_) peakGyroAbs_ = gyroAbs;
      if (--postRemaining_ == 0 || storeCount_ >= kMaxSegmentSamples) {
        out = closeEvent(sample.tMs);
        return true;
      }
      return false;
    }
  }
  return false;
}

}  // namespace capture
