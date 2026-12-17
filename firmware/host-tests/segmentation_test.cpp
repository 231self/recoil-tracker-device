// Host unit tests for the segmentation onset triggers
// (firmware/recoil-tracker/segmentation.*): the original rearward trigger
// plus the multi-axis triggers from OpenSpec task 2.2 — lateral (|aY|),
// vertical (sign-strict aZ < 0), yaw rate, pitch rate. Every trigger is
// covered for: a crossing opens an event, a below-threshold signal does
// not, the sign convention, the close timing (release -> postContext window
// -> emission), and the unchanged label rule (recoil needs the rearward
// accel peak + flip gyro signature; anything else is unknown).
//
// Build (from the repo root):
//   g++ -std=c++11 -Wall -Wextra -Werror -Ifirmware/recoil-tracker
//     firmware/host-tests/segmentation_test.cpp
//     firmware/recoil-tracker/segmentation.cpp -o build/segmentation_test
//   ./build/segmentation_test
// Exit 0 = all checks pass.

#include <cstdio>
#include <string>

#include "segmentation.h"

namespace {

int failures = 0;

void check(bool ok, const char* what, const std::string& detail = "") {
  if (ok) {
    std::printf("PASS %s\n", what);
  } else {
    failures++;
    std::printf("FAIL %s%s%s\n", what, detail.empty() ? "" : ": ",
                detail.c_str());
  }
}

// Segmenter driver: 1 ms between samples (well inside the 4 ms gap limit).
struct Rig {
  capture::Segmenter seg;
  uint32_t nowMs = 0;
  contract::SegmentRecord out{};
  int emitted = 0;

  explicit Rig(const capture::SegmenterConfig& cfg) { seg.reset(cfg); }

  // Feeds one sample; returns true when a segment completed.
  bool step(float ax, float ay, float az, float gx, float gy, float gz) {
    ImuCapture::Sample s{};
    s.accelMps2[0] = ax;
    s.accelMps2[1] = ay;
    s.accelMps2[2] = az;
    s.gyroRadS[0] = gx;
    s.gyroRadS[1] = gy;
    s.gyroRadS[2] = gz;
    s.tMs = nowMs++;
    s.satFlags = 0;
    bool done = seg.push(s, out);
    if (done) emitted++;
    return done;
  }

  void run(int n, float ax, float ay, float az, float gx, float gy,
           float gz) {
    for (int i = 0; i < n; i++) step(ax, ay, az, gx, gy, gz);
  }
};

// Shared test config: defaults for every threshold/axis, with a short
// post-context window so the close-timing arithmetic is exact and small.
capture::SegmenterConfig testConfig() {
  capture::SegmenterConfig cfg;
  cfg.postContextSamples = 10;
  return cfg;
}

// Closes an open event: one release sample (signal below the exit
// threshold) then exactly postContextSamples further samples. Verifies
// the emission lands on the LAST post-context sample, not before/after.
void expectCloseTiming(Rig& rig, float ax, float ay, float az, float gx,
                       float gy, float gz, int postContextSamples) {
  rig.step(ax, ay, az, gx, gy, gz);  // release sample -> PostContext
  check(rig.emitted == 0, "close: no emission on the release sample");
  rig.run(postContextSamples - 1, ax, ay, az, gx, gy, gz);
  check(rig.emitted == 0, "close: still quiet inside the post-context window");
  rig.step(ax, ay, az, gx, gy, gz);
  check(rig.emitted == 1, "close: emits on the final post-context sample");
}

// --- Rearward trigger (original path — must stay byte-for-byte the same
// open/close behavior) -----------------------------------------------
void testRearwardTrigger() {
  const capture::SegmenterConfig cfg = testConfig();

  Rig below(cfg);
  below.run(60, 20.0f, 0, 0, 0, 0, 0);  // 20 m/s^2 < 29.4 (3 g)
  check(below.emitted == 0, "rearward: below-threshold accel does not open");

  Rig streak(cfg);
  streak.run(3, 40.0f, 0, 0, 0, 0, 0);  // 3 < minOnsetSamples (4)
  streak.run(60, 0, 0, 0, 0, 0, 0);
  check(streak.emitted == 0, "rearward: crossing shorter than the streak");

  Rig open(cfg);
  open.run(4, 40.0f, 0, 0, 0, 0, 0);  // streak reached -> event open
  open.run(3, 40.0f, 0, 0, 0, 0, 0);  // sustained above the exit threshold
  check(open.emitted == 0, "rearward: crossing opens (no early emission)");
  expectCloseTiming(open, 0, 0, 0, 0, 0, 0, cfg.postContextSamples);
  check(open.out.label == contract::Label::Unknown,
        "rearward: onset without flip signature -> unknown");
  check(std::string(open.seg.lastTriggerName()) == "axis",
        "rearward: heartbeat trigger name is axis");

  // Rearward onset WITH the full mechanical shot sequence (firing impulse
  // + slide rear impact + slide return inside the G45 model windows) -> recoil.
  {
    capture::SegmenterConfig shotCfg = testConfig();
    shotCfg.postContextSamples = 60;  // capture the slide cycle after release
    Rig flip(shotCfg);
    flip.run(10, 0, 0, 9.8f, 0, 0, 0);          // pre-context
    flip.run(4, 40.0f, 0, 9.8f, 0, 4.0f, 0);    // firing impulse (t=10..13)
    flip.run(3, 0, 0, 9.8f, 0, 0, 0);           // release -> PostContext
    // Slide rear impact at t=20 (+10 ms from onset), return at t=38 (+28 ms).
    flip.run(3, 0, 0, 9.8f, 0, 0, 0);
    flip.step(15.0f, 0, 9.8f, 0, 0, 0);
    flip.run(17, 0, 0, 9.8f, 0, 0, 0);
    flip.step(12.0f, 0, 9.8f, 0, 0, 0);
    flip.run(60, 0, 0, 9.8f, 0, 0, 0);
    check(flip.emitted == 1, "full shot: emits one recoil segment");
    check(flip.out.label == contract::Label::Recoil,
          "full mechanical shot sequence -> recoil");
    check(flip.seg.shotConfirmations() == 1, "shot confirmation counted");
    check(flip.seg.lastPattern().confirmed, "pattern result confirmed");
  }

  // Same single impulse WITHOUT slide impacts is only Unknown now.
  {
    Rig shake(cfg);
    shake.run(4, 40.0f, 0, 0, 0, 4.0f, 0);
    shake.run(2, 40.0f, 0, 0, 0, 4.0f, 0);
    expectCloseTiming(shake, 0, 0, 0, 0, 4.0f, 0, cfg.postContextSamples);
    check(shake.out.label == contract::Label::Unknown,
          "single impulse + flip gyro without slide cycle -> unknown");
  }
}

// --- Lateral trigger (|aY| > 4 g, symmetric) --------------------------
void testLateralTrigger() {
  const capture::SegmenterConfig cfg = testConfig();

  Rig below(cfg);
  below.run(60, 0, 39.0f, 0, 0, 0, 0);  // 39.0 < 39.2 (4 g)
  check(below.emitted == 0, "lateral: below-threshold accel does not open");

  Rig pos(cfg);
  pos.run(4, 0, 40.0f, 0, 0, 0, 0);
  check(pos.emitted == 0, "lateral: +Y crossing opens");
  expectCloseTiming(pos, 0, 0, 0, 0, 0, 0, cfg.postContextSamples);
  check(std::string(pos.seg.lastTriggerName()) == "axis",
        "lateral: heartbeat trigger name is axis");

  Rig neg(cfg);  // symmetric: -4 g side must open too
  neg.run(4, 0, -40.0f, 0, 0, 0, 0);
  expectCloseTiming(neg, 0, 0, 0, 0, 0, 0, cfg.postContextSamples);
  check(neg.emitted == 1, "lateral: -Y crossing opens (symmetric)");

  // A lateral onset alone is not recoil, even with a flip-sized gyro peak.
  Rig label(cfg);
  label.run(4, 0, -40.0f, 0, 0, 4.0f, 0);
  expectCloseTiming(label, 0, 0, 0, 0, 4.0f, 0, cfg.postContextSamples);
  check(label.out.label == contract::Label::Unknown,
        "lateral: no rearward peak -> unknown even with flip gyro");
}

// --- Vertical trigger (aZ < -3 g, sign-strict: Z is up) ---------------
void testVerticalTrigger() {
  const capture::SegmenterConfig cfg = testConfig();

  Rig below(cfg);
  below.run(60, 0, 0, -29.0f, 0, 0, 0);  // 29.0 < 29.4 (3 g)
  check(below.emitted == 0, "vertical: below-threshold downward does not open");

  Rig up(cfg);  // +Z (upward) must NOT open a "< -3 g" trigger
  up.run(60, 0, 0, 40.0f, 0, 0, 0);
  check(up.emitted == 0, "vertical: +Z spike does not open (sign-strict)");

  Rig down(cfg);
  down.run(4, 0, 0, -40.0f, 0, 0, 0);
  check(down.emitted == 0, "vertical: -Z crossing opens");
  expectCloseTiming(down, 0, 0, 0, 0, 0, 0, cfg.postContextSamples);
  check(std::string(down.seg.lastTriggerName()) == "axis",
        "vertical: heartbeat trigger name is axis");
}

// --- Yaw rate trigger (|wZ| > 600 deg/s = 10.472 rad/s, symmetric) ----
void testYawTrigger() {
  const capture::SegmenterConfig cfg = testConfig();

  Rig below(cfg);
  below.run(60, 0, 0, 0, 0, 0, 10.0f);  // 10.0 < 10.472
  check(below.emitted == 0, "yaw: below-threshold rate does not open");

  Rig pos(cfg);
  pos.run(4, 0, 0, 0, 0, 0, 11.0f);
  check(pos.emitted == 0, "yaw: +rate crossing opens");
  expectCloseTiming(pos, 0, 0, 0, 0, 0, 0, cfg.postContextSamples);
  check(std::string(pos.seg.lastTriggerName()) == "yaw",
        "yaw: heartbeat trigger name is yaw");
  check(pos.out.label == contract::Label::Unknown,
        "yaw: rate onset alone -> unknown (label rule unchanged)");

  Rig neg(cfg);  // symmetric: -600 deg/s side must open too
  neg.run(4, 0, 0, 0, 0, 0, -11.0f);
  expectCloseTiming(neg, 0, 0, 0, 0, 0, 0, cfg.postContextSamples);
  check(neg.emitted == 1, "yaw: -rate crossing opens (symmetric)");
}

// --- Pitch rate trigger (|wY| > 450 deg/s = 7.854 rad/s, symmetric) ---
void testPitchTrigger() {
  const capture::SegmenterConfig cfg = testConfig();

  Rig below(cfg);
  below.run(60, 0, 0, 0, 0, 7.5f, 0);  // 7.5 < 7.854
  check(below.emitted == 0, "pitch: below-threshold rate does not open");

  Rig pos(cfg);
  pos.run(4, 0, 0, 0, 0, 8.0f, 0);
  check(pos.emitted == 0, "pitch: +rate crossing opens");
  expectCloseTiming(pos, 0, 0, 0, 0, 0, 0, cfg.postContextSamples);
  check(std::string(pos.seg.lastTriggerName()) == "pitch",
        "pitch: heartbeat trigger name is pitch");
  check(pos.out.label == contract::Label::Unknown,
        "pitch: rate onset alone -> unknown (label rule unchanged)");

  Rig neg(cfg);  // symmetric
  neg.run(4, 0, 0, 0, 0, -8.0f, 0);
  expectCloseTiming(neg, 0, 0, 0, 0, 0, 0, cfg.postContextSamples);
  check(neg.emitted == 1, "pitch: -rate crossing opens (symmetric)");
}

// Heartbeat spelling before any event.
void testTriggerNameInitial() {
  Rig rig(testConfig());
  check(std::string(rig.seg.lastTriggerName()) == "none",
        "trigger name: none before the first event");
}

}  // namespace

int main() {
  testTriggerNameInitial();
  testRearwardTrigger();
  testLateralTrigger();
  testVerticalTrigger();
  testYawTrigger();
  testPitchTrigger();
  if (failures == 0) {
    std::printf("ALL_SEGMENTATION_TESTS_OK\n");
    return 0;
  }
  std::printf("%d FAILURE(S)\n", failures);
  return 1;
}
