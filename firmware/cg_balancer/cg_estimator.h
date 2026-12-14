#ifndef CG_ESTIMATOR_H
#define CG_ESTIMATOR_H

#include "config.h"

/**
 * Tracks estimated chamber fluid volumes (mL), computes Center of Gravity (CG)
 * coordinates and % MAC, and enforces tank safety bounds.
 */
struct TankSystem {
  float volFwdMl;
  float volAftMl;
  float volPortMl;
  float volStbdMl;

  // Optional virtual/known external payload for telemetry correlation
  float extMassG;
  float extStationCm;

  void initDefaults() {
    volFwdMl = INITIAL_TANK_VOL_ML;
    volAftMl = INITIAL_TANK_VOL_ML;
    volPortMl = (NUM_AXES == 2) ? INITIAL_TANK_VOL_ML : 0.0f;
    volStbdMl = (NUM_AXES == 2) ? INITIAL_TANK_VOL_ML : 0.0f;
    extMassG = 0.0f;
    extStationCm = 0.0f;
  }

  // Returns true if requested pitch flow (+: Aft -> Fwd, -: Fwd -> Aft) is safe
  bool canPumpPitch(float normalizedCmd) const {
    if (normalizedCmd > 0.01f) {
      return (volAftMl > TANK_MIN_SAFE_ML) && (volFwdMl < TANK_MAX_SAFE_ML);
    }
    if (normalizedCmd < -0.01f) {
      return (volFwdMl > TANK_MIN_SAFE_ML) && (volAftMl < TANK_MAX_SAFE_ML);
    }
    return false;
  }

  // Returns true if requested roll flow (+: Stbd -> Port, -: Port -> Stbd) is safe
  bool canPumpRoll(float normalizedCmd) const {
    if (NUM_AXES < 2) return false;
    if (normalizedCmd > 0.01f) {
      return (volStbdMl > TANK_MIN_SAFE_ML) && (volPortMl < TANK_MAX_SAFE_ML);
    }
    if (normalizedCmd < -0.01f) {
      return (volPortMl > TANK_MIN_SAFE_ML) && (volStbdMl < TANK_MAX_SAFE_ML);
    }
    return false;
  }

  // Updates tracked volumes based on actual flow rate (mL/s) over dtSec
  void integratePitchFlow(float flowMlPerSec, float dtSec) {
    float dv = flowMlPerSec * dtSec;
    if (dv > 0.0f) {
      float maxTransfer = min(volAftMl - TANK_MIN_SAFE_ML, TANK_MAX_SAFE_ML - volFwdMl);
      if (maxTransfer < 0.0f) maxTransfer = 0.0f;
      if (dv > maxTransfer) dv = maxTransfer;
      volAftMl -= dv;
      volFwdMl += dv;
    } else if (dv < 0.0f) {
      float amt = -dv;
      float maxTransfer = min(volFwdMl - TANK_MIN_SAFE_ML, TANK_MAX_SAFE_ML - volAftMl);
      if (maxTransfer < 0.0f) maxTransfer = 0.0f;
      if (amt > maxTransfer) amt = maxTransfer;
      volFwdMl -= amt;
      volAftMl += amt;
    }
  }

  void integrateRollFlow(float flowMlPerSec, float dtSec) {
    if (NUM_AXES < 2) return;
    float dv = flowMlPerSec * dtSec;
    if (dv > 0.0f) {
      float maxTransfer = min(volStbdMl - TANK_MIN_SAFE_ML, TANK_MAX_SAFE_ML - volPortMl);
      if (maxTransfer < 0.0f) maxTransfer = 0.0f;
      if (dv > maxTransfer) dv = maxTransfer;
      volStbdMl -= dv;
      volPortMl += dv;
    } else if (dv < 0.0f) {
      float amt = -dv;
      float maxTransfer = min(volPortMl - TANK_MIN_SAFE_ML, TANK_MAX_SAFE_ML - volStbdMl);
      if (maxTransfer < 0.0f) maxTransfer = 0.0f;
      if (amt > maxTransfer) amt = maxTransfer;
      volPortMl -= amt;
      volStbdMl += amt;
    }
  }

  float totalMassG() const {
    return BEAM_DRY_MASS_G + volFwdMl + volAftMl + volPortMl + volStbdMl + extMassG;
  }

  // Longitudinal CG station in cm (negative = Forward/Nose, positive = Aft/Tail)
  float cgPitchCm() const {
    float moment = (volAftMl - volFwdMl) * ARM_PITCH_CM + (extMassG * extStationCm);
    return moment / totalMassG();
  }

  // Lateral CG station in cm (negative = Port, positive = Starboard)
  float cgRollCm() const {
    if (NUM_AXES < 2) return 0.0f;
    float moment = (volStbdMl - volPortMl) * ARM_ROLL_CM;
    return moment / totalMassG();
  }

  // Converts longitudinal CG station into aviation-style % MAC
  float percentMAC() const {
    return ((cgPitchCm() - MAC_LE_OFFSET_CM) / CHORD_LENGTH_CM) * 100.0f;
  }

  bool isWithinSafeEnvelope() const {
    float mac = percentMAC();
    return (mac >= SAFE_MAC_MIN_PCT) && (mac <= SAFE_MAC_MAX_PCT);
  }
};

#endif
