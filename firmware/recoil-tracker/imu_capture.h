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
  // Drain batch (pairs of accel+gyro): the FIFO watermark AND the direct
  // read size used by the watermark fast path. INT1 is a non-latched level
  // while the FIFO holds >= kDrainBatchPairs pairs, so a pin-high batch can
  // be loaded with ONE register read (2 I2C transactions) instead of the
  // library available()'s three register reads (6 transactions) — on this
  // core each transaction carries ~1 ms of fixed cost beyond wire time, so
  // transactions dominate the batch budget (16 pairs = 10 ms of sensor
  // time at 1600 Hz; the boot self-check prints the measured load time).
  static constexpr uint8_t kDrainBatchPairs = 16;
  // Bulk drain bound per poll() pass. One batch load blocks loop() for
  // ~batchUs (10.4 ms on the round-6 bench), so this bound caps how long
  // a pass can monopolize loop() (BLE/tx/pops wait): 8 batches ≈ 87 ms
  // worst case today, ≈ 40 ms once the load reaches the ~5 ms wire-time
  // target. It is deliberately NOT kRingCapacity/kDrainBatchPairs (32):
  // that bound made passes last ~333 ms (bench pass=13/5s) while never
  // improving throughput — a load slower than the 10 ms arrival period
  // of 16 pairs caps throughput no matter how many batches stack up.
  // Ring safety: the pop loop drains the ring unconditionally after every
  // pass, so pass-start residue is at most the probe's one delivered
  // batch (16) and one pass pushes ≤ 8*16 = 128 → ≤144 ≪ 512 =
  // kRingCapacity; overrun is structurally impossible (round-5's
  // dropped=16 came from a 32-batch pass stacking on the probe residue).
  static constexpr int kMaxBatchesPerPass = 8;

  // Saturation/clamp flag bits live in sample_sanitizer.h (capture::kSat*).

  struct Sample {
    float accelMps2[3];  // x, y, z [m/s^2]
    float gyroRadS[3];   // x, y, z [rad/s], index-paired with accel
    uint32_t tMs;        // ms since session start (tracker monotonic clock)
    uint8_t satFlags;    // capture::kSat* bitmask
  };

  // Initializes the BMI270 at 1600 Hz accel+gyro ODR, +/-16 g and
  // +/-2000 dps ranges, and arms the FIFO watermark interrupt (INT1).
  // sessionStartMs anchors sample timestamps to the session clock.
  bool begin(uint32_t sessionStartMs);

  // One-shot drain probe (SELF_CHECK line + phase lines). Deliberately
  // NOT part of begin(): the sketch calls it only AFTER the first
  // heartbeat, so setup() always completes (advertising + heartbeat #1
  // are never held hostage by a probe fault) and the probe's evidence
  // prints with the serial port already open. Raises the watermark to
  // the drain batch, collects up to three fast batch loads (fastest =
  // the authoritative drain-batch-us), reads the config registers,
  // APS bit, and per-transaction timings back, prints ONE verdict
  // (SELF_CHECK_OK/FAIL = gate only; keepup=ok|slow = advisory speed
  // against the arrival period), and degrades to the stock
  // available() fallback (pin=fail) instead of ever killing the boot.
  void runDrainProbe();

  // Drains the FIFO into the ring buffer. Call from loop() when the
  // watermark interrupt fired (or as a periodic fallback). Each call
  // empties the FIFO completely (bulk path — repeated drain batches within
  // one pass) instead of taking one batch per loop pass, so throughput
  // follows the 1600 Hz ODR rather than loop-pass latency. Batches with
  // INT1 high load through the 2-transaction watermark fast path; the
  // library available() stays as the fallback.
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

  // Drain-path observability (heartbeated by recoil-tracker.ino; counters
  // are boot-lifetime monotonic and the sketch prints per-heartbeat
  // deltas):
  //   fastBatchLoads  — watermark fast path loaded a batch (pin high,
  //                     one register read)
  //   fallbackLoads   — library available() loaded a batch (pin low, pin
  //                     gate unverified, or fast read failed)
  //   failedFastLoads — pin was high but the fast read failed (then fell
  //                     back, so a fast-fail also shows in fallbackLoads)
  //   lastBatchLoadUs — µs spent in the most recent batch load (either
  //                     path), split below into its two phases. There is
  //                     NO arrival wait anywhere in the load: poll()
  //                     checks the INT1 GPIO level BEFORE timing and
  //                     bmi2_read_fifo_data is one register read + one
  //                     2-byte config read + a 450 µs APS delay (source
  //                     verified), so the whole measured time is bus/
  //                     driver cost.
  //   lastBatchReadUs — phase 1: bmi2_read_fifo_data (the 192-byte I2C
  //                     read + config read + APS delay).
  //   lastBatchExtractUs — phase 2: the two Bosch extractors + pairing
  //                     + clamp (pure CPU; expected tens of µs).
  //                     A read≈total result localizes any overrun to the
  //                     transport; the probe's us96= (a 96-byte read of
  //                     the same shape) then discriminates per-byte cost
  //                     (us96 ≈ half) from a fixed per-read stall.
  uint32_t fastBatchLoads() const { return fastLoads_; }
  uint32_t fallbackLoads() const { return fbLoads_; }
  uint32_t failedFastLoads() const { return failLoads_; }
  uint32_t lastBatchLoadUs() const { return lastBatchUs_; }
  // Phase split of the most recent fast load (measured inside
  // TrackerImu::loadWatermarkBatch; defined in imu_capture.cpp).
  uint32_t lastBatchReadUs() const;
  uint32_t lastBatchExtractUs() const;
  // INT1 level gate verified by the boot self-check (fast path eligible).
  bool pinGateOk() const { return pinGateOk_; }
  // Watermark interrupt ASSERTIONS since boot (rising edges seen by the
  // library's IRQ handler — BoschSensorClass::onInterrupt attaches
  // InterruptIn.rise()). With a permanent FIFO backlog INT1 sits HIGH
  // forever, so no rising edges occur and this stays 0 even though the
  // drain works off the GPIO level; it returns once the FIFO dips below
  // the watermark between drains. The sketch prints a per-heartbeat
  // delta.
  uint32_t watermarkIrqCount() const;
  // Observed INT1 GPIO level TRANSITIONS since boot (counted from poll()
  // itself, independent of the IRQ path): 0 = the pin never changed
  // level (permanent backlog); after the drain keeps up, ≈2 transitions
  // per drain batch. Sketch prints a per-heartbeat delta.
  uint32_t watermarkLevelEdges() const { return levelEdges_; }

 private:
  void push(const float accelG[3], const float gyroDps[3], uint32_t nowMs);
  // Pops every pending batch pair (fast or library path) into push().
  void popPendingBatch();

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
  int batchPairs_ = 0;      // pairs in the batch currently being popped
  uint32_t batchDrainMs_ = 0;
  uint32_t lastPollMs_ = 0;
  // Boot-lifetime drain-path self-check state (see imu_capture.cpp).
  bool drainChecked_ = false;
  bool pinGateOk_ = false;  // INT1 level gate verified at boot
  // Drain-path observability counters (see accessors above).
  uint32_t fastLoads_ = 0;
  uint32_t fbLoads_ = 0;
  uint32_t failLoads_ = 0;
  uint32_t lastBatchUs_ = 0;
  // INT1 level-transition counter (see watermarkLevelEdges).
  uint32_t levelEdges_ = 0;
  bool lastLevel_ = false;
  bool levelSeen_ = false;
};

#endif  // RECOIL_TRACKER_IMU_CAPTURE_H
