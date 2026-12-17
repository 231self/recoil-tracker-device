// First-order analytic pistol shot / slide-cycle model (pure C++, host-
// testable). It does NOT detect shots from sensor data yet: it predicts the
// expected mechanical budget and timing from a firearm profile so detection
// rules can be defined from physics instead of a fixed g threshold.
//
// Units are SI (kg, m, N, s) internally; profiles keep human-friendly
// millimetres/grains/grams. Values carry a provenance note where the stock
// Glock data is not published by the manufacturer.
#ifndef RECOIL_TRACKER_SHOT_MODEL_H
#define RECOIL_TRACKER_SHOT_MODEL_H

#include <stdint.h>

namespace shot {

struct FirearmProfile {
  const char* name;

  // Official GLOCK 45 specifications (us.glock.com, 2026): empty, empty
  // magazine, and loaded weights; external dimensions; barrel length.
  float gunMassEmptyG;
  float gunMassLoadedG;
  float barrelLengthMm;
  float slideLengthMm;
  float slideWidthMm;
  float overallLengthMm;

  // Non-official stock values (community/aftermarket measurements pending
  // bench verification):
  // - slideMassG: stripped OEM G45/G19 Gen5 slide ~6.17 oz (175 g), barrel
  //   and recoil-spring assembly excluded (barrel unlocks after the short
  //   locked travel and stops; the slide keeps moving).
  // - slideTravelM: community G19 slide travel ~1.1 in (28 mm).
  // - springPreloadN / springFullOpenN: DPM Systems captured system for
  //   Glock 19/45 Gen4-5 lists 10 lbf at battery and 24 lbf full open
  //   (44.5 N / 106.8 N) as a proxy for the stock 18 lbf spring assembly.
  float slideMassG;
  float slideTravelMm;
  float springPreloadN;
  float springFullOpenN;
};

struct CartridgeProfile {
  const char* name;
  float bulletMassGr;
  float muzzleVelocityMps;
  // Powder/gas terms are estimates unless a load is measured. Typical
  // 9x19 120 gr practice load used here: 5.5 gr powder, 1200 m/s gas.
  float powderMassGr;
  float gasVelocityMps;
};

struct SlidePrediction {
  // Linear momentum budget (bullet + estimated propellant gas).
  float bulletMomentumNs;
  float gasMomentumNs;
  float totalRecoilImpulseNs;
  // Free-recoil velocity/energy of the whole loaded pistol (no hand).
  float freeRecoilVelocityMps;
  float freeRecoilEnergyJ;
  // Spring/slide model.
  float springRateNPerM;
  float springWorkJ;
  float minSlideVelocityMps;
  float slideMomentumNs;
  // Ideal simple-harmonic half cycle (battery -> rear -> battery), and the
  // rearward time to the full-travel stop using the minimum-energy velocity.
  float halfCycleMs;
  float rearImpactMs;
};

/** GLOCK 45 with the stock-profile values documented above. */
FirearmProfile glock45Profile();

/** Generic 9x19 ~120 gr practice load (120 gr at 360 m/s). */
CartridgeProfile cartridge120Gr9mm();

/** First-order slide-cycle prediction; does not model hand/mount damping. */
SlidePrediction predictSlide(const FirearmProfile& gun,
                             const CartridgeProfile& cartridge);

const char* provenanceNote();

}  // namespace shot

#endif  // RECOIL_TRACKER_SHOT_MODEL_H
