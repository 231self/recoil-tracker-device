#include "imu_capture.h"

// Arduino.h stays in the implementation: the header is pure C++ so the
// host tests in firmware/host-tests/ can include it (same convention as
// sample_sanitizer.h).
#include <Arduino.h>
#include <Wire.h>

#include <Arduino_BMI270_BMM150.h>
#include <math.h>

namespace {

// Unit conversions (library reports g and deg/s; protocol requires SI).
constexpr float kGToMps2 = 9.80665f;
constexpr float kDpsToRad = 0.017453292519943295f;  // pi / 180
// Saturation thresholds (SI): flag when |value| is within ~2.5% of the
// configured range limits (+/-4 g = 39.2266 m/s^2, +/-2000 dps).
constexpr float kAccelSatMps2 = 38.245935f;  // 3.9 g
constexpr float kGyroSatRadS = 33.161356f;   // 1900 dps

// Limits enforced by sanitizeSample before any sample reaches the ring.
const capture::SanitizeLimits kSanitizeLimits;

// The library's stock configure_sensor() runs at 100 Hz; this subclass
// reuses its pin/config setup with the 1600 Hz paired ODR required by
// OpenSpec task 2.1 (bore-frame capture at 1.6 kHz).
class TrackerImu : public BoschSensorClass {
 public:
  TrackerImu() : BoschSensorClass(Wire1) {}

 protected:
  int8_t configure_sensor(struct bmi2_dev* dev) override {
    int8_t rslt;
    uint8_t sens_list[2] = {BMI2_ACCEL, BMI2_GYRO};

    struct bmi2_int_pin_config int_pin_cfg;
    int_pin_cfg.pin_type = BMI2_INT1;
    int_pin_cfg.int_latch = BMI2_INT_NON_LATCH;
    int_pin_cfg.pin_cfg[0].lvl = BMI2_INT_ACTIVE_HIGH;
    int_pin_cfg.pin_cfg[0].od = BMI2_INT_PUSH_PULL;
    int_pin_cfg.pin_cfg[0].output_en = BMI2_INT_OUTPUT_ENABLE;
    int_pin_cfg.pin_cfg[0].input_en = BMI2_INT_INPUT_DISABLE;

    struct bmi2_sens_config sens_cfg[2];
    sens_cfg[0].type = BMI2_ACCEL;
    sens_cfg[0].cfg.acc.bwp = BMI2_ACC_OSR2_AVG2;
    sens_cfg[0].cfg.acc.odr = BMI2_ACC_ODR_1600HZ;
    sens_cfg[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;
    sens_cfg[0].cfg.acc.range = BMI2_ACC_RANGE_4G;
    sens_cfg[1].type = BMI2_GYRO;
    sens_cfg[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;
    sens_cfg[1].cfg.gyr.bwp = BMI2_GYR_OSR2_MODE;
    sens_cfg[1].cfg.gyr.odr = BMI2_GYR_ODR_1600HZ;
    sens_cfg[1].cfg.gyr.range = BMI2_GYR_RANGE_2000;
    sens_cfg[1].cfg.gyr.ois_range = BMI2_GYR_OIS_2000;

    rslt = bmi2_set_int_pin_config(&int_pin_cfg, dev);
    if (rslt != BMI2_OK) return rslt;
    rslt = bmi2_map_data_int(BMI2_DRDY_INT, BMI2_INT1, dev);
    if (rslt != BMI2_OK) return rslt;
    rslt = bmi2_set_sensor_config(sens_cfg, 2, dev);
    if (rslt != BMI2_OK) return rslt;
    rslt = bmi2_sensor_enable(sens_list, 2, dev);
    return rslt;
  }
};

TrackerImu imu;

// Watermark interrupt callback: runs on the library's event thread and only
// flips this flag; FIFO draining and ring pushes stay in loop() context.
volatile bool watermarkFired = false;

void onWatermarkInterrupt() { watermarkFired = true; }

// A loss event = at least this many samples produced but never delivered
// (125 ms at 1600 Hz). Larger than any recoverable FIFO backlog
// (BMI270 holds ~170 sample pairs / ~106 ms), so drain jitter and queued
// backlog never count — only samples overwritten before delivery do.
constexpr uint32_t kLossEventSamples = 200;

// I2C clock for the FIFO drain. The library never raises it, and its
// begin() (re)creates the mbed I2C object at the 100 kHz default, so the
// clock is set explicitly AFTER imu.begin(). At 100 kHz one batch load
// (int-status + fifo-length + 96-byte FIFO read) blocks ~10 ms for 5 ms
// of sensor data — a hard ~800 samples/s ceiling against the 1600 Hz
// paired ODR. The BMI270 is specified up to 400 kHz, where the same load
// takes ~2.5 ms (verified on the bench round — not yet run).
constexpr uint32_t kI2CClockHz = 400000;

}  // namespace

bool ImuCapture::begin(uint32_t sessionStartMs) {
  sessionStartMs_ = sessionStartMs;
  head_ = tail_ = 0;
  dropped_ = saturated_ = 0;
  pendingInBatch_ = poppedInBatch_ = 0;
  watermarkFired = false;
  stampGrid_ = capture::StampGrid{};
  lossDetector_.reset();  // data-loss events are per session (boot = session 0)
  // hwStarted_ is boot-lifetime: never reset here. mbed Thread::start
  // (inside onInterrupt) may only run once, so sensor init and interrupt
  // arming happen on the first begin() only — session restarts must not
  // re-run them.

  if (!hwStarted_) {
    if (!imu.begin()) {
      hardwareOk_ = false;
      return false;
    }
    // Must follow imu.begin(): the library's begin() calls Wire.begin(),
    // which recreates the mbed I2C object and would reset any clock set
    // before it.
    Wire1.setClock(kI2CClockHz);
    imu.onInterrupt(onWatermarkInterrupt);
    imu.setContinuousMode();  // FIFO accel+gyro, watermark on INT1
    hwStarted_ = true;
  }
  hardwareOk_ = true;
  return true;
}

void ImuCapture::poll() {
  if (!hardwareOk_) return;

  // availability() costs an I2C int-status read; only poll when the
  // watermark interrupt fired or as a slow fallback (2 ms) so a missed
  // interrupt cannot stall capture.
  uint32_t nowMs = millis();
  if (!watermarkFired && pendingInBatch_ == 0 &&
      uint32_t(nowMs - lastPollMs_) < 2) {
    return;
  }
  watermarkFired = false;
  lastPollMs_ = nowMs;

  // Bulk drain: keep loading and popping watermark batches until the
  // FIFO reports none (or the per-pass bound is hit). Taking ONE batch
  // per pass made throughput follow loop-pass latency: the bench
  // measured ~280 samples/s = one 8-sample batch per ~28.6 ms pass,
  // while 1600 Hz paired needs a batch every 5 ms (5.7x short).
  for (int batches = 0; batches < kMaxBatchesPerPass; batches++) {
    if (pendingInBatch_ == 0) {
      // Loads a fresh FIFO batch (up to 8 sample pairs) when data is
      // available; returns 0 otherwise (FIFO caught up / below the
      // watermark), which ends the drain for this pass. After this call
      // the accel and gyro sample counters are equal, so popping pairs
      // keeps them index-aligned.
      int batch = imu.accelerationAvailable();
      if (batch <= 0) break;
      pendingInBatch_ = batch;
      poppedInBatch_ = 0;
      batchDrainMs_ = nowMs;
    }
    while (pendingInBatch_ > 0) {
      float ax, ay, az, gx, gy, gz;
      if (!imu.readAcceleration(ax, ay, az)) break;
      if (!imu.readGyroscope(gx, gy, gz)) break;
      float accelG[3] = {ax, ay, az};
      float gyroDps[3] = {gx, gy, gz};
      push(accelG, gyroDps, batchDrainMs_);
      poppedInBatch_++;
      pendingInBatch_--;
    }
    if (pendingInBatch_ > 0) break;  // mid-batch read failure: retry next pass
  }
}

void ImuCapture::push(const float accelG[3], const float gyroDps[3],
                      uint32_t nowMs) {
  // Timestamps: samples in a FIFO batch arrive at the paired ODR; anchor
  // the newest sample at drain time and space the rest by one sample period
  // (1000/1600 ms = 0.625 ms, expressed as (n*5)/8 ms integer math).
  uint32_t behind = uint32_t(kFifoBatchSize - 1 - poppedInBatch_);
  uint32_t elapsed = uint32_t(nowMs - sessionStartMs_);
  uint32_t spacing = (behind * 5u) / 8u;
  uint32_t tMs = elapsed > spacing ? elapsed - spacing : 0;

  // Monotonic stamp: never before the previous sample (prevents the
  // unsigned-gap wrap in segmentation).
  tMs = stampGrid_.stamp(tMs);
  // Discrete loss accounting: counts samples the FIFO never delivered
  // (real overrun), independent of sanitize (they were delivered here).
  lossDetector_.observe(tMs, kLossEventSamples);

  // SI conversion, then sanitize BEFORE anything touches the ring:
  // non-finite components reject the whole sample (dropped here; the ring
  // stays clean, the time grid stays monotonic — the hole is sub-ms and
  // real losses still show in fifoOverflows); out-of-range values are
  // clamped to the configured +/-4 g / +/-2000 dps limits and flagged.
  float accel[3];
  float gyro[3];
  for (int i = 0; i < 3; i++) {
    accel[i] = accelG[i] * kGToMps2;
    gyro[i] = gyroDps[i] * kDpsToRad;
  }
  uint8_t sat = 0;
  if (!capture::sanitizeSample(accel, gyro, kSanitizeLimits, &sat)) {
    nonFiniteDropped_++;
    return;
  }
  // Near-limit saturation flags (within ~2.5% of either range limit).
  for (int i = 0; i < 3; i++) {
    if (fabsf(accel[i]) >= kAccelSatMps2) {
      sat |= uint8_t(capture::kSatAccelX << i);
    }
    if (fabsf(gyro[i]) >= kGyroSatRadS) {
      sat |= uint8_t(capture::kSatGyroX << i);
    }
  }

  Sample& slot = ring_[uint32_t(head_) % kRingCapacity];
  for (int i = 0; i < 3; i++) {
    slot.accelMps2[i] = accel[i];
    slot.gyroRadS[i] = gyro[i];
  }
  slot.tMs = tMs;
  slot.satFlags = sat;
  if (sat) saturated_++;

  head_++;
  if (uint32_t(head_ - tail_) > kRingCapacity) {
    tail_++;  // drop oldest on overflow; counted for diagnostics
    dropped_++;
  }
}

bool ImuCapture::pop(Sample& out) {
  if (tail_ == head_) return false;
  out = ring_[uint32_t(tail_) % kRingCapacity];
  tail_++;
  return true;
}

size_t ImuCapture::available() const {
  return size_t(head_ - tail_);
}
