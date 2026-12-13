// FIFO buffer-contract test for ImuCapture::loadWatermarkBatch (gap P0-3
// round 5): pins the drain-batch read/extract arithmetic against the REAL
// Bosch headerless extractor (bmi2.c, compiled from the installed
// Arduino_BMI270_BMM150 library).
//
// What it pins:
//  1. the drain read size is a MULTIPLE OF 12 (one accel+gyro tick) — any
//     other size starts the next FIFO read mid-tick and corrupts every
//     following batch;
//  2. the OLD contract (declared extract length == read size) ends with
//     BMI2_W_FIFO_EMPTY (=1, a benign WARNING, not an error) and drops
//     exactly the last pair — that warning rejection was the round-4
//     pin=fail boot regression;
//  3. the NEW contract (declared = read + 6 frame tail) accepts the final
//     frame, yields all 16 pairs, and gyro count == accel count;
//  4. the extractor NEVER writes outside the caller's buffer — canary
//     guards around a byte-exact replica of TrackerImu::fastData_
//     (round-5's bounds insurance for the hardware crash).
//
// Build: see the "FIFO boundary test" step in .github/workflows/ci.yml.
// Exit 0 = all checks pass.

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "bmi2.h"  // real driver: -I <lib>/src/utilities/BMI270-Sensor-API

namespace {

int failures = 0;

void check(bool ok, const char* what, const std::string& detail = std::string()) {
  if (ok) {
    std::printf("PASS %s%s%s\n", what, detail.empty() ? "" : " ",
                detail.c_str());
  } else {
    std::printf("FAIL %s%s%s\n", what, detail.empty() ? "" : " ",
                detail.c_str());
    failures++;
  }
}

// Mirrors TrackerImu's drain-batch constants (imu_capture.cpp).
constexpr uint16_t kDrainPairs = 16;
constexpr uint16_t kReadBytes = uint16_t(kDrainPairs) * 12;  // 192
constexpr uint16_t kTail = 6;  // declared extract length = read + 6
constexpr size_t kGuard = 16;

// Canary-guarded replica of TrackerImu::fastData_ (the guard bytes stand
// in for the adjacent TrackerImu members an OOB write would smash on
// hardware).
struct GuardedBuf {
  uint8_t guardBefore[kGuard];
  uint8_t data[kReadBytes + kTail];  // byte-exact fastData_ size
  uint8_t guardAfter[kGuard];
};

bool guardsIntact(const GuardedBuf& b) {
  for (size_t i = 0; i < kGuard; i++) {
    if (b.guardBefore[i] != 0xA5) return false;
    if (b.guardAfter[i] != 0x5A) return false;
  }
  return true;
}

// The extract path performs no I2C, but null_ptr_check() requires the
// interface callbacks to be present (it rejects a zeroed bmi2_dev with
// BMI2_E_NULL_PTR — hit while writing this test).
BMI2_INTF_RETURN_TYPE dummyRead(uint8_t, uint8_t*, uint32_t, void*) {
  return 0;
}
BMI2_INTF_RETURN_TYPE dummyWrite(uint8_t, const uint8_t*, uint32_t, void*) {
  return 0;
}
void dummyDelay(uint32_t, void*) {}

}  // namespace

int main() {
  // 1. Tick alignment invariant.
  check(kReadBytes % 12 == 0, "drain read size is a multiple of 12");

  // Payload byte must not collide with the driver's sentinel patterns
  // (headerless dummy frame {0x01,0x7F,0x00,0x80} and the config-check
  // pattern {0x00,0x80}x3) — otherwise frames get skipped as dummies.
  const uint8_t b = 0x12;
  check(b != 0x01 && b != BMI2_FIFO_HEADERLESS_DUMMY_BYTE_1 &&
            b != BMI2_FIFO_HEADERLESS_DUMMY_BYTE_2 &&
            b != BMI2_FIFO_HEADERLESS_DUMMY_BYTE_3 &&
            b != BMI2_FIFO_LSB_CONFIG_CHECK &&
            b != BMI2_FIFO_MSB_CONFIG_CHECK,
        "payload byte avoids driver sentinel patterns");

  GuardedBuf buf;
  std::memset(buf.guardBefore, 0xA5, kGuard);
  std::memset(buf.guardAfter, 0x5A, kGuard);
  std::memset(buf.data, b, sizeof buf.data);

  // Minimal device state — exactly what the extract path reads:
  // dummy_byte (I2C = 0), sens_en_stat (no S4S virtual time), resolution,
  // and the default axis remap (as bmi2_sec_init installs it — an
  // all-zero remap would index remap_data[] out of range).
  bmi2_dev dev{};
  dev.dummy_byte = 0;
  dev.sens_en_stat = 0;
  dev.resolution = 16;
  dev.read = dummyRead;
  dev.write = dummyWrite;
  dev.delay_us = dummyDelay;
  dev.remap = {BMI2_MAP_X_AXIS, BMI2_POS_SIGN, BMI2_MAP_Y_AXIS,
               BMI2_POS_SIGN, BMI2_MAP_Z_AXIS, BMI2_POS_SIGN};

  bmi2_sens_axes_data acc[kDrainPairs];
  bmi2_sens_axes_data gyr[kDrainPairs];

  bmi2_fifo_frame fifo{};
  fifo.data = buf.data;
  // What bmi2_read_fifo_data() would have set after a 192-byte read with
  // header disabled and accel+gyro enabled (the real flow sets these from
  // the FIFO_CONFIG register inside bmi2_read_fifo_data).
  fifo.header_enable = 0;
  fifo.data_enable = BMI2_FIFO_ACC_EN | BMI2_FIFO_GYR_EN;

  // ---- Phase A: the OLD contract (declared length == read size) ----
  // The driver's boundary "(idx + 6) < length" rejects the frame ending
  // exactly at the buffer end (186 + 6 == 192), so extract_accel finishes
  // with BMI2_W_FIFO_EMPTY (=1, a benign WARNING) and n = 15 — exactly
  // what round-4's "!= BMI2_OK" check rejected (pin=fail on hardware).
  fifo.length = kReadBytes;
  uint16_t n = kDrainPairs;
  int r = bmi2_extract_accel(acc, &n, &fifo, &dev);
  check(r == BMI2_W_FIFO_EMPTY, "old contract ends with the benign warning",
        " r=" + std::to_string(r));
  check(n == kDrainPairs - 1, "old contract drops exactly the last pair",
        " n=" + std::to_string(n));
  check(guardsIntact(buf), "old contract: no OOB write (canaries intact)");

  // ---- Phase B: the NEW contract (declared = read + 6) ----
  // Same buffer; indices reset exactly like reset_fifo_frame_structure()
  // does inside bmi2_read_fifo_data().
  fifo.length = kReadBytes + kTail;
  fifo.acc_byte_start_idx = 0;
  fifo.gyr_byte_start_idx = 0;
  n = kDrainPairs;
  r = bmi2_extract_accel(acc, &n, &fifo, &dev);
  check(r == BMI2_OK, "new contract: final frame accepted (status OK)",
        " r=" + std::to_string(r));
  check(n == kDrainPairs, "new contract: all 16 pairs extracted",
        " n=" + std::to_string(n));
  uint16_t ng = n;
  (void)bmi2_extract_gyro(gyr, &ng, &fifo, &dev);
  check(ng == n, "new contract: gyro count matches accel count",
        " ng=" + std::to_string(ng));
  check(guardsIntact(buf), "new contract: no OOB write (canaries intact)");

  // ---- Phase C: clamp invariant (firmware clamps n regardless) ----
  check(n <= kDrainPairs, "extract output within buffer capacity",
        " n=" + std::to_string(n));

  if (failures == 0) {
    std::printf("FIFO_BOUNDARY_TESTS_OK\n");
    return 0;
  }
  std::printf("FIFO_BOUNDARY_TESTS_FAIL %d failure(s)\n", failures);
  return 1;
}
