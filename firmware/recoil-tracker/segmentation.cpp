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
  haveLastSample_ = false;
  seq_ = 0;
  emitted_ = 0;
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
  // Rearward onset with a muzzle-flip rotation => recoil; an onset without
  // the flip signature falls back to unknown (spec: sharp onset with
  // rearward acceleration AND muzzle-flip rotation).
  bool flipSignature = peakGyroAbs_ >= config_.flipGyroThresholdRadS;
  bool accelSignature =
      peakAccelAbs_ >= config_.rearwardAccelThresholdMps2;
  seg.label = (flipSignature && accelSignature) ? contract::Label::Recoil
                                                : contract::Label::Unknown;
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
      if (gap) onsetStreak_ = 0;
      if (rearward >= config_.rearwardAccelThresholdMps2) {
        onsetStreak_++;
      } else {
        onsetStreak_ = 0;
      }
      if (onsetStreak_ >= config_.minOnsetSamples) {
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
      if (rearward < config_.exitAccelThresholdMps2) {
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
