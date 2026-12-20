/**
 * @file    PIDController.cpp
 * @brief   PIDController implementation (float math, clamping, anti-windup).
 */
#include "PIDController.h"

PIDController::PIDController()
    : kp_(0.0f), ki_(0.0f), kd_(0.0f),
      outMin_(0.0f), outMax_(0.0f),
      integral_(0.0f), prevError_(0.0f), hasPrev_(false),
      gainsSet_(false), limitsSet_(false) {}

void PIDController::setGains(float kp, float ki, float kd) {
  if (kp < 0.0f || ki < 0.0f || kd < 0.0f) {
    return;  // Negative gains rejected; direction is handled by the caller.
  }
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
  gainsSet_ = true;
}

void PIDController::setOutputLimits(float minOutput, float maxOutput) {
  if (!(minOutput < maxOutput)) {
    return;  // Invalid range rejected.
  }
  outMin_ = minOutput;
  outMax_ = maxOutput;
  limitsSet_ = true;
}

void PIDController::reset() {
  integral_  = 0.0f;
  prevError_ = 0.0f;
  hasPrev_   = false;
}

bool PIDController::compute(float error, uint32_t dtMs, float& output) {
  if (!isConfigured() || dtMs == 0) {
    return false;
  }

  const float dt = static_cast<float>(dtMs) / 1000.0f;  // seconds

  // P: proportional to the current error.
  const float p = kp_ * error;

  // I: candidate integral, accepted below only if it does not wind up.
  const float candidateIntegral = integral_ + error * dt;

  // D: rate of change of the error. Skipped on the first call (no history).
  const float d = hasPrev_ ? kd_ * (error - prevError_) / dt : 0.0f;

  const float unclamped = p + ki_ * candidateIntegral + d;

  if (unclamped > outMax_) {
    output = outMax_;
    if (error < 0.0f) integral_ = candidateIntegral;  // helps leave saturation
  } else if (unclamped < outMin_) {
    output = outMin_;
    if (error > 0.0f) integral_ = candidateIntegral;  // helps leave saturation
  } else {
    output = unclamped;
    integral_ = candidateIntegral;
  }

  prevError_ = error;
  hasPrev_   = true;
  return true;
}

bool PIDController::isConfigured() const { return gainsSet_ && limitsSet_; }
