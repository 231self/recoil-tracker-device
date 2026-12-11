// BMI270 capture: FIFO watermark-interrupt driven accel+gyro sampling at
// 1600 Hz (the BMI270's maximum clean paired ODR for accel and gyro),
// drained into a ring buffer of raw samples in protocol SI units
// (m/s^2, rad/s) — see protocol/README.md "Units".
//
// Capture frame: the Arduino_BMI270_BMM150 library maps the sensor onto the
// Nano 33 BLE board frame (x = -sensorY, y = -sensorX, z = sensorZ). The
// bore-aligned frame is applied by the calibration routine (OpenSpec task
// 2.5, pending) — exported samples currently live in the board frame.
#ifndef RECOIL_TRACKER_IMU_CAPTURE_H
#define RECOIL_TRACKER_IMU_CAPTURE_H

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

class ImuCapture {
 public:
  // Ring capacity: 512 samples = 320 ms at 1600 Hz (~16 KB RAM). The ring
  // only has to cover loop stalls (BLE notifies), not whole events.
  static constexpr size_t kRingCapacity = 512;
  static constexpr float kSampleRateHz = 1600.0f;
  static constexpr uint8_t kFifoBatchSize = 8;  // library watermark batch

  // Per-axis saturation flags (accel range +/-4 g, gyro range +/-2000 dps;
  // values near either range limit are flagged as saturated).
  static constexpr uint8_t kSatAccelX = 1u << 0;
  static constexpr uint8_t kSatAccelY = 1u << 1;
  static constexpr uint8_t kSatAccelZ = 1u << 2;
  static constexpr uint8_t kSatGyroX = 1u << 3;
  static constexpr uint8_t kSatGyroY = 1u << 4;
  static constexpr uint8_t kSatGyroZ = 1u << 5;

  struct Sample {
    float accelMps2[3];  // x, y, z [m/s^2]
    float gyroRadS[3];   // x, y, z [rad/s], index-paired with accel
    uint32_t tMs;        // ms since session start (tracker monotonic clock)
    uint8_t satFlags;    // kSat* bitmask
  };

  // Initializes the BMI270 at 1600 Hz accel+gyro ODR, +/-4 g and
  // +/-2000 dps ranges, and arms the FIFO watermark interrupt (INT1).
  // sessionStartMs anchors sample timestamps to the session clock.
  bool begin(uint32_t sessionStartMs);

  // Drains the FIFO into the ring buffer. Call from loop() when the
  // watermark interrupt fired (or as a periodic fallback).
  void poll();

  bool pop(Sample& out);
  size_t available() const;
  uint32_t droppedSamples() const { return dropped_; }
  uint32_t saturatedSamples() const { return saturated_; }
  // Sample-timestamp gaps >4 ms (FIFO overrun or loop stall), monotonic
  // for the boot; surfaced as identity's fifoOverflows (gatt-binding.md).
  uint32_t fifoOverflows() const { return fifoOverflows_; }
  bool hardwareOk() const { return hardwareOk_; }

 private:
  void push(const float accelG[3], const float gyroDps[3], uint32_t nowMs);

  Sample ring_[kRingCapacity];
  volatile uint32_t head_ = 0;  // monotonic; slot = head % kRingCapacity
  volatile uint32_t tail_ = 0;
  uint32_t sessionStartMs_ = 0;
  uint32_t dropped_ = 0;
  uint32_t saturated_ = 0;
  uint32_t fifoOverflows_ = 0;  // boot-lifetime; not reset per session
  bool hardwareOk_ = false;
  bool hwStarted_ = false;  // mbed interrupt thread starts only once

  // Monotonic timestamp clamp: never stamp a sample before the previous
  // one (prevents unsigned-gap wrap in segmentation).
  uint32_t lastStampedMs_ = 0;
  bool haveStamped_ = false;

  // FIFO batch drain bookkeeping (single-threaded, loop context).
  int pendingInBatch_ = 0;
  int poppedInBatch_ = 0;
  uint32_t batchDrainMs_ = 0;
  uint32_t lastPollMs_ = 0;
};

#endif  // RECOIL_TRACKER_IMU_CAPTURE_H
