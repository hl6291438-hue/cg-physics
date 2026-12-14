#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <Arduino.h>

enum class ControlMode : uint8_t {
  MANUAL = 0,
  PID_AUTO = 1,
  BANG_BANG = 2
};

/**
 * Closed-loop controller supporting both PID (with anti-windup, deadband,
 * and derivative-on-measurement) and Bang-Bang modes for science fair comparison.
 */
class BalanceController {
public:
  float kp;
  float ki;
  float kd;
  float deadbandDeg;
  float integralLimit;
  ControlMode mode;

  BalanceController(float p, float i, float d, float deadband, float iLimit)
      : kp(p),
        ki(i),
        kd(d),
        deadbandDeg(deadband),
        integralLimit(iLimit),
        mode(ControlMode::PID_AUTO),
        integral_(0.0f),
        prevMeasurement_(0.0f),
        hasPrev_(false),
        lastOutput_(0.0f) {}

  void reset() {
    integral_ = 0.0f;
    hasPrev_ = false;
    lastOutput_ = 0.0f;
  }

  /**
   * Computes normalized pump command in [-1.0, +1.0].
   * Positive error (target - measurement > 0) produces positive command.
   */
  float update(float setpointDeg, float measurementDeg, float dtSec) {
    if (mode == ControlMode::MANUAL || dtSec <= 0.0001f) {
      lastOutput_ = 0.0f;
      return 0.0f;
    }

    float error = setpointDeg - measurementDeg;

    if (fabsf(error) <= deadbandDeg) {
      // Gently bleed integral inside deadband to avoid windup chatter
      integral_ *= 0.92f;
      prevMeasurement_ = measurementDeg;
      hasPrev_ = true;
      lastOutput_ = 0.0f;
      return 0.0f;
    }

    if (mode == ControlMode::BANG_BANG) {
      lastOutput_ = (error > 0.0f) ? 1.0f : -1.0f;
      prevMeasurement_ = measurementDeg;
      hasPrev_ = true;
      return lastOutput_;
    }

    // Proportional term
    float pTerm = kp * error;

    // Derivative on measurement avoids spikes when setpoint changes
    float dMeas = 0.0f;
    if (hasPrev_) {
      dMeas = (measurementDeg - prevMeasurement_) / dtSec;
    }
    float dTerm = -kd * dMeas;
    prevMeasurement_ = measurementDeg;
    hasPrev_ = true;

    // Conditional integration (anti-windup)
    float tentative = pTerm + ki * integral_ + dTerm;
    bool saturatedHigh = (tentative >= 1.0f && error > 0.0f);
    bool saturatedLow  = (tentative <= -1.0f && error < 0.0f);
    if (!saturatedHigh && !saturatedLow) {
      integral_ += error * dtSec;
      float maxI = (ki > 0.0001f) ? (integralLimit / ki) : 0.0f;
      if (integral_ > maxI) integral_ = maxI;
      if (integral_ < -maxI) integral_ = -maxI;
    }

    float output = pTerm + ki * integral_ + dTerm;
    if (output > 1.0f) output = 1.0f;
    if (output < -1.0f) output = -1.0f;
    lastOutput_ = output;
    return output;
  }

  float lastOutput() const { return lastOutput_; }
  float integralState() const { return integral_; }

private:
  float integral_;
  float prevMeasurement_;
  bool hasPrev_;
  float lastOutput_;
};

#endif
