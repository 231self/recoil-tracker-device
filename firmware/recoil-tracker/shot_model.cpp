#include "shot_model.h"

#include <math.h>

namespace shot {

namespace {
constexpr float kKgPerGrain = 0.00006479891f;
constexpr float kKgPerG = 0.001f;
constexpr float kPi = 3.14159265358979323846f;
}  // namespace

FirearmProfile glock45Profile() {
  FirearmProfile p{};
  p.name = "Glock 45 (9x19, Gen5)";
  p.gunMassEmptyG = 616.0f;
  p.gunMassLoadedG = 860.0f;
  p.barrelLengthMm = 102.0f;
  p.slideLengthMm = 174.0f;
  p.slideWidthMm = 25.5f;
  p.overallLengthMm = 189.0f;
  p.slideMassG = 175.0f;
  p.slideTravelMm = 28.0f;
  p.springPreloadN = 44.5f;    // 10 lbf at battery (DPM proxy)
  p.springFullOpenN = 106.8f;  // 24 lbf at full open (DPM proxy)
  return p;
}

CartridgeProfile cartridge120Gr9mm() {
  CartridgeProfile c{};
  c.name = "9x19 ~120 gr practice (default 360 m/s)";
  c.bulletMassGr = 120.0f;
  c.muzzleVelocityMps = 360.0f;
  c.powderMassGr = 5.5f;
  c.gasVelocityMps = 1200.0f;
  return c;
}

SlidePrediction predictSlide(const FirearmProfile& gun,
                             const CartridgeProfile& cartridge) {
  SlidePrediction out{};

  const float bulletKg = cartridge.bulletMassGr * kKgPerGrain;
  const float powderKg = cartridge.powderMassGr * kKgPerGrain;
  out.bulletMomentumNs = bulletKg * cartridge.muzzleVelocityMps;
  out.gasMomentumNs = powderKg * cartridge.gasVelocityMps;
  out.totalRecoilImpulseNs = out.bulletMomentumNs + out.gasMomentumNs;

  const float gunKg = gun.gunMassLoadedG * kKgPerG;
  out.freeRecoilVelocityMps =
      gunKg > 0.0f ? out.totalRecoilImpulseNs / gunKg : 0.0f;
  out.freeRecoilEnergyJ =
      0.5f * gunKg * out.freeRecoilVelocityMps * out.freeRecoilVelocityMps;

  const float slideKg = gun.slideMassG * kKgPerG;
  const float travelM = gun.slideTravelMm * 0.001f;
  out.springRateNPerM =
      travelM > 0.0f ? (gun.springFullOpenN - gun.springPreloadN) / travelM : 0.0f;
  if (out.springRateNPerM < 0.0f) out.springRateNPerM = 0.0f;
  out.springWorkJ =
      gun.springPreloadN * travelM + 0.5f * out.springRateNPerM * travelM * travelM;
  out.minSlideVelocityMps =
      slideKg > 0.0f ? sqrtf(2.0f * out.springWorkJ / slideKg) : 0.0f;
  out.slideMomentumNs = slideKg * out.minSlideVelocityMps;

  if (slideKg > 0.0f && out.springRateNPerM > 0.0f) {
    const float omega = sqrtf(out.springRateNPerM / slideKg);
    out.halfCycleMs = (kPi / omega) * 1000.0f;
    // Time to full travel when starting with exactly the minimum energy:
    // x(t) = (v0/omega) sin(wt) + (F0/k)(cos(wt) - 1) reaches travel at
    // the turning point of the shifted oscillator.
    const float offset = gun.springPreloadN / out.springRateNPerM;
    const float ratio =
        offset > 0.0f ? out.minSlideVelocityMps / (omega * offset) : 1.0f;
    out.rearImpactMs = (atanf(ratio) / omega) * 1000.0f;
  }
  return out;
}

const char* provenanceNote() {
  return "G45 dimensions/weights: GLOCK official; slide mass/travel and "
         "spring forces: community/aftermarket proxies pending bench check";
}

}  // namespace shot
