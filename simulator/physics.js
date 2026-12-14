/**
 * Physics & Control Engine for the Automated Aircraft CG Balancing Simulator.
 * Matches the geometry and PID math in firmware/cg_balancer and simulation_python/.
 */
(function (global) {
  "use strict";

  const G_ACCEL = 9.81;

  class PIDAxisController {
    constructor(kp = 0.16, ki = 0.02, kd = 0.05, deadbandDeg = 0.4) {
      this.kp = kp;
      this.ki = ki;
      this.kd = kd;
      this.deadbandDeg = deadbandDeg;
      this.integralLimit = 0.45;
      this.integral = 0;
      this.prevMeas = null;
    }

    reset() {
      this.integral = 0;
      this.prevMeas = null;
    }

    update(mode, setpointDeg, measDeg, dt) {
      if (mode === "MANUAL" || dt <= 0) return 0;

      const error = setpointDeg - measDeg;
      if (Math.abs(error) <= this.deadbandDeg) {
        this.integral *= 0.92;
        this.prevMeas = measDeg;
        return 0;
      }

      if (mode === "BANGBANG") {
        this.prevMeas = measDeg;
        return error > 0 ? 1 : -1;
      }

      const pTerm = this.kp * error;
      const dMeas = this.prevMeas === null ? 0 : (measDeg - this.prevMeas) / dt;
      const dTerm = -this.kd * dMeas;
      this.prevMeas = measDeg;

      const tentative = pTerm + this.ki * this.integral + dTerm;
      const satHigh = tentative >= 1 && error > 0;
      const satLow = tentative <= -1 && error < 0;
      if (!satHigh && !satLow) {
        this.integral += error * dt;
        const maxI = this.ki > 1e-4 ? this.integralLimit / this.ki : 0;
        this.integral = Math.max(-maxI, Math.min(maxI, this.integral));
      }

      const out = pTerm + this.ki * this.integral + dTerm;
      return Math.max(-1, Math.min(1, out));
    }
  }

  class AircraftCGSimulator {
    constructor() {
      // Geometry (SI units internally, exposed in cm / mL / g)
      this.armPitchM = 0.22; // 22 cm
      this.armRollM = 0.16;  // 16 cm
      this.beamMassKg = 0.42;
      this.beamCGDropM = 0.022; // Pivot 2.2 cm above beam structural CG for smooth restoring torque
      this.fluidDropM = 0.015;
      this.inertiaBeam = 0.014; // kg*m^2
      this.damping = 0.032;     // Pivot + anti-slosh damping

      this.tankMinMl = 20;
      this.tankMaxMl = 280;
      this.maxAngleDeg = 18;
      this.maxFlowMlS = 4.0;

      this.chordCm = 14.0;
      this.macLeCm = -4.2; // 30% MAC at pivot (0 cm)
      this.safeMacMin = 18.0;
      this.safeMacMax = 36.0;

      this.pitchCtrl = new PIDAxisController();
      this.rollCtrl = new PIDAxisController();

      this.reset();
    }

    reset() {
      this.axes = 1; // 1 = 2-tank pitch, 2 = 4-tank pitch+roll
      this.mode = "PID"; // "PID" | "BANGBANG" | "MANUAL"
      this.targetPitchDeg = 0;
      this.targetRollDeg = 0;

      this.vol = { fwd: 150, aft: 150, port: 150, stbd: 150 };
      this.payloadMassG = 0;
      this.payloadPosCm = -18;

      this.pitchDeg = 0;
      this.pitchVelDps = 0;
      this.rollDeg = 0;
      this.rollVelDps = 0;

      this.flowPitchMlS = 0;
      this.flowRollMlS = 0;

      this.pitchCtrl.reset();
      this.rollCtrl.reset();
    }

    setChamberVolume(tank, newMl, conserveTotal = false) {
      const clamped = Math.max(this.tankMinMl, Math.min(this.tankMaxMl, newMl));
      if (!conserveTotal) {
        this.vol[tank] = clamped;
        return;
      }

      const opposite = { fwd: "aft", aft: "fwd", port: "stbd", stbd: "port" }[tank];
      const delta = clamped - this.vol[tank];
      const oppTarget = this.vol[opposite] - delta;
      if (oppTarget < this.tankMinMl) {
        const allowedDelta = this.vol[opposite] - this.tankMinMl;
        this.vol[tank] += allowedDelta;
        this.vol[opposite] = this.tankMinMl;
      } else if (oppTarget > this.tankMaxMl) {
        const allowedDelta = this.tankMaxMl - this.vol[opposite];
        this.vol[tank] -= allowedDelta;
        this.vol[opposite] = this.tankMaxMl;
      } else {
        this.vol[tank] = clamped;
        this.vol[opposite] = oppTarget;
      }
    }

    getCGMetrics() {
      const mFwd = this.vol.fwd / 1000;
      const mAft = this.vol.aft / 1000;
      const mPort = this.axes === 2 ? this.vol.port / 1000 : 0;
      const mStbd = this.axes === 2 ? this.vol.stbd / 1000 : 0;
      const mPay = this.payloadMassG / 1000;

      const totalMassKg = this.beamMassKg + mFwd + mAft + mPort + mStbd + mPay;
      const momentPitchKgM = (mAft - mFwd) * this.armPitchM + mPay * (this.payloadPosCm / 100);
      const momentRollKgM = this.axes === 2 ? (mStbd - mPort) * this.armRollM : 0;

      const cgPitchCm = (momentPitchKgM / totalMassKg) * 100;
      const cgRollCm = (momentRollKgM / totalMassKg) * 100;
      const macPct = ((cgPitchCm - this.macLeCm) / this.chordCm) * 100;
      const safeMAC = macPct >= this.safeMacMin && macPct <= this.safeMacMax;

      const totalFluidMl =
        this.vol.fwd + this.vol.aft + (this.axes === 2 ? this.vol.port + this.vol.stbd : 0);

      return {
        totalMassKg,
        cgPitchCm,
        cgRollCm,
        macPct,
        safeMAC,
        totalFluidMl
      };
    }

    step(dt) {
      // 1. Run PID/Bang-Bang controller
      // Positive pitchDeg (nose up / aft-heavy) -> negative controller output -> negate to get +flow (Aft -> Fwd)
      let cmdPitch = 0;
      let cmdRoll = 0;
      if (this.mode !== "MANUAL") {
        cmdPitch = -this.pitchCtrl.update(this.mode, this.targetPitchDeg, this.pitchDeg, dt);
        if (this.axes === 2) {
          cmdRoll = -this.rollCtrl.update(this.mode, this.targetRollDeg, this.rollDeg, dt);
        }
      }

      // 2. Apply tank safety limits while pumping
      this.flowPitchMlS = this._applyTransfer("aft", "fwd", cmdPitch * this.maxFlowMlS, dt);
      if (this.axes === 2) {
        this.flowRollMlS = this._applyTransfer("stbd", "port", cmdRoll * this.maxFlowMlS, dt);
      } else {
        this.flowRollMlS = 0;
      }

      // 3. Rotational dynamics (Pitch)
      const mFwd = this.vol.fwd / 1000;
      const mAft = this.vol.aft / 1000;
      const mPort = this.axes === 2 ? this.vol.port / 1000 : 0;
      const mStbd = this.axes === 2 ? this.vol.stbd / 1000 : 0;
      const mPay = this.payloadMassG / 1000;

      const thetaRad = (this.pitchDeg * Math.PI) / 180;
      const omegaRad = (this.pitchVelDps * Math.PI) / 180;

      const imbalancePitchKgM = (mAft - mFwd) * this.armPitchM + mPay * (this.payloadPosCm / 100);
      const restoringKgM =
        this.beamMassKg * this.beamCGDropM + (mFwd + mAft + mPort + mStbd + mPay) * this.fluidDropM;

      const torquePitch =
        imbalancePitchKgM * G_ACCEL * Math.cos(thetaRad) -
        restoringKgM * G_ACCEL * Math.sin(thetaRad) -
        this.damping * omegaRad;

      const inertiaPitch =
        this.inertiaBeam +
        (mFwd + mAft) * (this.armPitchM * this.armPitchM) +
        mPay * Math.pow(this.payloadPosCm / 100, 2);

      const alphaRad = torquePitch / inertiaPitch;
      let nextOmega = omegaRad + alphaRad * dt;
      let nextThetaDeg = this.pitchDeg + ((nextOmega * 180) / Math.PI) * dt;

      if (nextThetaDeg > this.maxAngleDeg) {
        nextThetaDeg = this.maxAngleDeg;
        if (nextOmega > 0) nextOmega = 0;
      } else if (nextThetaDeg < -this.maxAngleDeg) {
        nextThetaDeg = -this.maxAngleDeg;
        if (nextOmega < 0) nextOmega = 0;
      }
      this.pitchDeg = nextThetaDeg;
      this.pitchVelDps = (nextOmega * 180) / Math.PI;

      // 4. Rotational dynamics (Roll, 4-tank mode)
      if (this.axes === 2) {
        const phiRad = (this.rollDeg * Math.PI) / 180;
        const pRad = (this.rollVelDps * Math.PI) / 180;
        const imbalanceRollKgM = (mStbd - mPort) * this.armRollM;
        const torqueRoll =
          imbalanceRollKgM * G_ACCEL * Math.cos(phiRad) -
          restoringKgM * G_ACCEL * Math.sin(phiRad) -
          this.damping * pRad;
        const inertiaRoll =
          this.inertiaBeam * 0.75 + (mPort + mStbd) * (this.armRollM * this.armRollM);
        const alphaRoll = torqueRoll / inertiaRoll;
        let nextP = pRad + alphaRoll * dt;
        let nextPhiDeg = this.rollDeg + ((nextP * 180) / Math.PI) * dt;
        if (nextPhiDeg > this.maxAngleDeg) {
          nextPhiDeg = this.maxAngleDeg;
          if (nextP > 0) nextP = 0;
        } else if (nextPhiDeg < -this.maxAngleDeg) {
          nextPhiDeg = -this.maxAngleDeg;
          if (nextP < 0) nextP = 0;
        }
        this.rollDeg = nextPhiDeg;
        this.rollVelDps = (nextP * 180) / Math.PI;
      } else {
        this.rollDeg = 0;
        this.rollVelDps = 0;
      }
    }

    _applyTransfer(srcOnPos, dstOnPos, requestedFlowMlS, dt) {
      if (Math.abs(requestedFlowMlS) < 0.01) return 0;
      const dv = requestedFlowMlS * dt;
      if (dv > 0) {
        const maxMove = Math.min(this.vol[srcOnPos] - this.tankMinMl, this.tankMaxMl - this.vol[dstOnPos]);
        if (maxMove <= 0.001) return 0;
        const actual = Math.min(dv, maxMove);
        this.vol[srcOnPos] -= actual;
        this.vol[dstOnPos] += actual;
        return actual / dt;
      } else {
        const maxMove = Math.min(this.vol[dstOnPos] - this.tankMinMl, this.tankMaxMl - this.vol[srcOnPos]);
        if (maxMove <= 0.001) return 0;
        const actual = Math.min(-dv, maxMove);
        this.vol[dstOnPos] -= actual;
        this.vol[srcOnPos] += actual;
        return -actual / dt;
      }
    }
  }

  const exportsObj = { PIDAxisController, AircraftCGSimulator };
  if (typeof module !== "undefined" && module.exports) {
    module.exports = exportsObj;
  } else {
    global.CGPhysics = exportsObj;
  }
})(typeof window !== "undefined" ? window : globalThis);
