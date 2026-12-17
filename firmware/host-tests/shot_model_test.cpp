// Host checks for the analytic G45/9mm shot/slide model.
#include <cmath>
#include <cstdio>

#include "shot_model.h"

namespace {
int failures = 0;
void check(bool ok, const char* what, float value = 0.0f) {
  if (ok) {
    std::printf("PASS %s (%.3f)\n", what, double(value));
  } else {
    failures++;
    std::printf("FAIL %s (%.3f)\n", what, double(value));
  }
}
bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }
}  // namespace

int main() {
  const auto gun = shot::glock45Profile();
  const auto ammo = shot::cartridge120Gr9mm();
  const auto p = shot::predictSlide(gun, ammo);

  // Hand-computed reference values:
  // bullet momentum = 0.0077759 kg * 360 m/s = 2.799 N*s
  check(near(p.bulletMomentumNs, 2.799f, 0.002f), "bullet momentum", p.bulletMomentumNs);
  // gas momentum = 0.0003564 kg * 1200 m/s = 0.428 N*s
  check(near(p.gasMomentumNs, 0.428f, 0.002f), "gas momentum", p.gasMomentumNs);
  check(near(p.totalRecoilImpulseNs, 3.227f, 0.004f), "total recoil impulse", p.totalRecoilImpulseNs);
  // free recoil: 3.227 / 0.860 kg = 3.752 m/s, 6.05 J
  check(near(p.freeRecoilVelocityMps, 3.752f, 0.01f), "free recoil velocity", p.freeRecoilVelocityMps);
  check(near(p.freeRecoilEnergyJ, 6.05f, 0.05f), "free recoil energy", p.freeRecoilEnergyJ);
  // spring: (106.8 - 44.5) / 0.028 = 2225 N/m
  check(near(p.springRateNPerM, 2225.0f, 5.0f), "spring rate", p.springRateNPerM);
  // work = 0.5*(44.5+106.8)*0.028 = 2.118 J
  check(near(p.springWorkJ, 2.118f, 0.01f), "spring work", p.springWorkJ);
  // min slide velocity = sqrt(2*2.118/0.175) = 4.92 m/s
  check(near(p.minSlideVelocityMps, 4.92f, 0.03f), "min slide velocity", p.minSlideVelocityMps);
  check(near(p.slideMomentumNs, 0.861f, 0.01f), "slide momentum", p.slideMomentumNs);
  // ideal half-cycle = pi*sqrt(0.175/2225)*1000 = 27.9 ms
  check(near(p.halfCycleMs, 27.86f, 0.2f), "ideal half cycle ms", p.halfCycleMs);
  check(p.rearImpactMs > 5.0f && p.rearImpactMs < 20.0f,
        "rear impact time in 5-20 ms range", p.rearImpactMs);

  // Sanity: heavier spring -> faster cycle (shorter half-cycle) and more work.
  auto heavy = gun;
  heavy.springPreloadN *= 1.2f;
  heavy.springFullOpenN *= 1.2f;
  const auto hp = shot::predictSlide(heavy, ammo);
  check(hp.springWorkJ > p.springWorkJ, "heavier spring needs more work", hp.springWorkJ);
  check(hp.minSlideVelocityMps > p.minSlideVelocityMps,
        "heavier spring needs more slide velocity", hp.minSlideVelocityMps);

  // Sanity: heavier slide -> slower minimum velocity and longer ideal cycle.
  auto heavySlide = gun;
  heavySlide.slideMassG *= 1.2f;
  const auto hs = shot::predictSlide(heavySlide, ammo);
  check(hs.minSlideVelocityMps < p.minSlideVelocityMps,
        "heavier slide needs less velocity", hs.minSlideVelocityMps);
  check(hs.halfCycleMs > p.halfCycleMs, "heavier slide has longer cycle", hs.halfCycleMs);

  if (failures == 0) {
    std::printf("SHOT_MODEL_TESTS_OK\n");
    return 0;
  }
  std::printf("SHOT_MODEL_TESTS_FAIL %d\n", failures);
  return 1;
}
