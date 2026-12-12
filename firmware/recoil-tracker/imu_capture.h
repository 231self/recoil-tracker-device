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

#include <stddef.h>
#include <stdint.h>

#include "sample_sanitizer.h"

class ImuCapture {
 public:
  // Ring capacity: 512 samples = 320 ms at 1600 Hz (~16 KB RAM). The ring
  // only has to cover loop stalls (BLE notifies), not whole events.
  static constexpr size_t kRingCapacity = 512;
  static constexpr float kSampleRateHz = 1600.0f;
  static constexpr uint8_t kFifoBatchSize = 8;  // library watermark batch
  // Bulk drain bound: at most one ring's worth of FIFO batches per poll()
  // pass. The consumer pops the whole ring immediately after poll(), so a
  // single pass can push exactly kRingCapacity samples without overrunning
  // the ring; bigger backlogs drain over consecutive passes.
  static constexpr int kMaxBatchesPerPass = kRingCapacity / kFifoBatchSize;

  // Saturation/clamp flag bits live in sample_sanitizer.h (capture::kSat*).

  struct Sample {
    float accelMps2[3];  // x, y, z [m/s^2]
    float gyroRadS[3];   // x, y, z [rad/s], index-paired with accel
    uint32_t tMs;        // ms since session start (tracker monotonic clock)
    uint8_t satFlags;    // capture::kSat* bitmask
  };

  // Initializes the BMI270 at 1600 Hz accel+gyro ODR, +/-4 g and
  // +/-2000 dps ranges, and arms the FIFO watermark interrupt (INT1).
  // sessionStartMs anchors sample timestamps to the session clock.
  bool begin(uint32_t sessionStartMs);

  // Drains the FIFO into the ring buffer. Call from loop() when the
  // watermark interrupt fired (or as a periodic fallback). Each call
  // empties the FIFO completely (bulk path — repeated 8-sample watermark
  // batches within one pass) instead of taking one batch per loop pass,
  // so throughput follows the 1600 Hz ODR rather than loop-pass latency.
  void poll();

  bool pop(Sample& out);
  size_t available() const;
  uint32_t droppedSamples() const { return dropped_; }
  uint32_t saturatedSamples() const { return saturated_; }
  // Discrete capture data-loss events: >= kLossEventSamples produced but
  // never delivered (real FIFO overrun — drain jitter never counts).
  // Zeroed at every session start (a boot starts a session); surfaced as
  // identity's fifoOverflows (gatt-binding.md).
  uint32_t fifoOverflows() const { return lossDetector_.events; }
  // Samples rejected by sanitizeSample (non-finite components) — dropped
  // before the ring so framing never sees them; boot-lifetime.
  uint32_t nonFiniteDropped() const { return nonFiniteDropped_; }
  bool hardwareOk() const { return hardwareOk_; }

 private:
  void push(const float accelG[3], const float gyroDps[3], uint32_t nowMs);

  Sample ring_[kRingCapacity];
  volatile uint32_t head_ = 0;  // monotonic; slot = head % kRingCapacity
  volatile uint32_t tail_ = 0;
  uint32_t sessionStartMs_ = 0;
  uint32_t dropped_ = 0;
  uint32_t saturated_ = 0;
  uint32_t nonFiniteDropped_ = 0;  // boot-lifetime; not reset per session
  bool hardwareOk_ = false;
  bool hwStarted_ = false;  // mbed interrupt thread starts only once

  // Monotonic timestamp grid (see capture::StampGrid): never stamps a
  // sample before the previous one.
  capture::StampGrid stampGrid_;
  // Discrete data-loss detector feeding fifoOverflows() (see
  // capture::LossDetector); reset per session.
  capture::LossDetector lossDetector_;

  // FIFO batch drain bookkeeping (single-threaded, loop context).
  int pendingInBatch_ = 0;
  int poppedInBatch_ = 0;
  uint32_t batchDrainMs_ = 0;
  uint32_t lastPollMs_ = 0;
};

#endif  // RECOIL_TRACKER_IMU_CAPTURE_H
