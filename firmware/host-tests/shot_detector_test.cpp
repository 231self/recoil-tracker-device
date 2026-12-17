// Host tests for the multi-phase shot detector (shot_pattern.*):
// trigger precursor -> firing impulse -> slide rear impact -> slide return
// -> optional next-round feed, with model-derived G45 timing windows.
#include <cstdio>
#include <cstring>
#include <vector>

#include "shot_pattern.h"

namespace {
int failures = 0;
void check(bool ok, const char* what) {
  if (ok) {
    std::printf("PASS %s\n", what);
  } else {
    failures++;
    std::printf("FAIL %s\n", what);
  }
}
bool near(float a, float b, float tol) { return (a - b) <= tol && (b - a) <= tol; }

struct Rig {
  std::vector<float> accel;
  std::vector<float> gyro;
  std::vector<uint32_t> times;
  uint32_t t = 0;

  void sample(float ax, float ay, float az, float gx, float gy, float gz) {
    accel.push_back(ax);
    accel.push_back(ay);
    accel.push_back(az);
    gyro.push_back(gx);
    gyro.push_back(gy);
    gyro.push_back(gz);
    times.push_back(t);
    t++;
  }
  void quiet(int n) {
    for (int i = 0; i < n; i++) sample(0, 0, 9.8f, 0, 0, 0);
  }
  void pulseAt(int atMs, float ax, float gy, int width = 1) {
    while (int(t) < atMs) quiet(1);
    for (int i = 0; i < width; i++) sample(ax, 0, 9.8f, 0, gy, 0);
  }
  shot::PatternResult run(const shot::DetectorConfig& cfg = shot::g45DetectorConfig()) const {
    return shot::analyzePattern(accel.data(), gyro.data(), times.data(),
                                times.size(), cfg);
  }
};

shot::PatternResult fullShot() {
  Rig r;
  // Trigger pull precursor: small lateral movement and rotation.
  r.sample(0, 5.0f, 9.8f, 0, 0.8f, 0);
  r.quiet(89);  // up to t=89
  // Firing impulse starts at t=90: rearward accel + muzzle-flip pitch rate.
  r.pulseAt(90, 40.0f, 4.0f, 2);
  r.quiet(88);  // through t=179; pulses added below overwrite positions
  // Add slide rear impact (+10 ms), return (+28 ms), feed (+34 ms).
  auto put = [&](int atMs, float ax) {
    r.accel[3 * atMs] = ax;
    r.gyro[3 * atMs + 1] = 0;
  };
  put(100, 15.0f);
  put(118, 12.0f);
  put(124, 6.0f);
  return r.run();
}
}  // namespace

int main() {
  const shot::DetectorConfig cfg = shot::g45DetectorConfig();
  check(cfg.rearWindowEndMs > cfg.rearWindowStartMs, "rear window is ordered");
  check(cfg.returnWindowEndMs > cfg.returnWindowStartMs, "return window is ordered");
  check(cfg.returnWindowStartMs >= cfg.rearWindowEndMs, "return window follows rear impact");

  const shot::PatternResult p = fullShot();
  check(p.confirmed, "full mechanical sequence confirms a shot");
  check(p.triggerPhase, "pre-shot trigger lateral/pitch movement recorded");
  check(p.shotPhase, "firing impulse phase recorded");
  check(p.slideRearImpact, "slide rear impact phase recorded");
  check(p.slideReturn, "slide return phase recorded");
  check(p.feedPhase, "optional next-round feed phase recorded");
  check(near(p.rearImpactMs, 10.0f, 1.01f), "rear impact at ~10 ms");
  check(near(p.returnMs, 28.0f, 1.01f), "slide return at ~28 ms");
  check(near(p.feedMs, 34.0f, 1.01f), "feed bump at ~34 ms");
  check(p.shotPeakAccelMps2 >= 40.0f, "shot peak preserved");
  check(p.shotPitchPeakRadS >= 4.0f, "shot pitch peak preserved");

  // Shaking: large accel+gyro pulse but no slide rear impact / return -> no shot.
  {
    Rig r;
    r.quiet(20);
    for (int i = 0; i < 20; i++) r.sample(50, 20, 9.8f, 2, 10, 2);
    r.quiet(100);
    const auto res = r.run();
    check(!res.confirmed, "single large shake without slide sequence is rejected");
    check(res.shotPhase, "shake still passes the firing-impulse candidate test");
  }

  // Rear impact only, missing return -> rejected.
  {
    Rig r;
    r.quiet(20);
    r.pulseAt(90, 40, 4, 2);
    r.quiet(80);
    r.accel[3 * 100] = 15.0f;
    const auto res = r.run();
    check(res.slideRearImpact && !res.slideReturn && !res.confirmed,
          "missing slide return is rejected");
  }

  // Return outside the model timing window -> rejected.
  {
    Rig r;
    r.quiet(20);
    r.pulseAt(90, 40, 4, 2);
    r.quiet(120);
    r.accel[3 * 100] = 15.0f;
    r.accel[3 * 150] = 12.0f;  // 60 ms after onset, too late
    const auto res = r.run();
    check(res.slideRearImpact && !res.slideReturn && !res.confirmed,
          "late slide return is rejected");
  }

  // Optional feed absent still confirms the shot.
  {
    Rig r;
    r.quiet(20);
    r.pulseAt(90, 40, 4, 2);
    r.quiet(80);
    r.accel[3 * 100] = 15.0f;
    r.accel[3 * 118] = 12.0f;
    const auto res = r.run();
    check(res.confirmed && res.slideRearImpact && res.slideReturn && !res.feedPhase,
          "shot confirms without the optional feed bump");
  }

  // Timestamp hole during the cycle invalidates the pattern.
  {
    Rig r;
    r.quiet(20);
    r.pulseAt(90, 40, 4, 2);
    r.quiet(80);
    r.accel[3 * 100] = 15.0f;
    r.accel[3 * 118] = 12.0f;
    for (size_t i = 105; i < r.times.size(); i++) r.times[i] += 10;
    const auto res = r.run();
    check(!res.confirmed, "timestamp gap during the slide cycle is rejected");
  }

  // Empty buffer.
  {
    const auto res = shot::analyzePattern(nullptr, nullptr, nullptr, 0, cfg);
    check(!res.confirmed && !res.shotPhase, "empty buffer is not a shot");
  }

  if (failures == 0) {
    std::printf("SHOT_DETECTOR_TESTS_OK\n");
    return 0;
  }
  std::printf("SHOT_DETECTOR_TESTS_FAIL %d\n", failures);
  return 1;
}
