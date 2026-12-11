#include "imu_capture.h"

#include <Arduino_BMI270_BMM150.h>
#include <math.h>

namespace {

// Unit conversions (library reports g and deg/s; protocol requires SI).
constexpr float kGToMps2 = 9.80665f;
constexpr float kDpsToRad = 0.017453292519943295f;  // pi / 180
// Saturation thresholds: flag when |value| is within ~2.5% of range limits.
constexpr float kAccelSatG = 3.9f;     // range +/-4 g
constexpr float kGyroSatDps = 1900.0f;  // range +/-2000 dps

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

bool saturates(float valueG, float limitG) { return fabsf(valueG) >= limitG; }

// Same gap threshold as segmentation's kMaxSampleGapMs: a forward jump
// beyond this means samples were lost (FIFO overrun or loop stall).
constexpr uint32_t kMaxSampleGapMs = 4;

}  // namespace

bool ImuCapture::begin(uint32_t sessionStartMs) {
  sessionStartMs_ = sessionStartMs;
  head_ = tail_ = 0;
  dropped_ = saturated_ = 0;
  pendingInBatch_ = poppedInBatch_ = 0;
  watermarkFired = false;
  lastStampedMs_ = 0;
  haveStamped_ = false;
  // fifoOverflows_ and hwStarted_ are boot-lifetime: never reset here.
  // mbed Thread::start (inside onInterrupt) may only run once, so sensor
  // init and interrupt arming happen on the first begin() only — session
  // restarts must not re-run them.

  if (!hwStarted_) {
    if (!imu.begin()) {
      hardwareOk_ = false;
      return false;
    }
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

  if (pendingInBatch_ == 0) {
    // Loads a fresh FIFO batch (8 sample pairs) when the watermark flag is
    // set; returns 0 otherwise. After this call the accel and gyro sample
    // counters are equal, so popping pairs keeps them index-aligned.
    int batch = imu.accelerationAvailable();
    if (batch <= 0) return;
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

  // Gap detection: a forward jump past the threshold means the FIFO
  // overran or the loop stalled (samples lost before the ring). Counted
  // per boot and exposed as identity's fifoOverflows.
  if (haveStamped_ && tMs > lastStampedMs_ + kMaxSampleGapMs) {
    fifoOverflows_++;
  }
  // Monotonic guarantee: never stamp a sample before the previous one
  // (prevents the unsigned-gap wrap in segmentation's gap check).
  if (haveStamped_ && tMs < lastStampedMs_) {
    tMs = lastStampedMs_;
  }
  lastStampedMs_ = tMs;
  haveStamped_ = true;

  Sample& slot = ring_[uint32_t(head_) % kRingCapacity];
  uint8_t sat = 0;
  for (int i = 0; i < 3; i++) {
    float a = accelG[i];
    float g = gyroDps[i];
    if (!isfinite(a) || saturates(a, kAccelSatG)) {
      sat |= uint8_t(kSatAccelX << i);
      if (!isfinite(a)) a = 0.0f;
    }
    if (!isfinite(g) || saturates(g, kGyroSatDps)) {
      sat |= uint8_t(kSatGyroX << i);
      if (!isfinite(g)) g = 0.0f;
    }
    slot.accelMps2[i] = a * kGToMps2;
    slot.gyroRadS[i] = g * kDpsToRad;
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
