/**
 * @file    PIDController.h
 * @brief   Generic single-axis PID controller (one instance per axis).
 *
 * Pure software, no hardware dependency.
 *   output = Kp*e + Ki*integral(e dt) + Kd*de/dt, clamped to [min, max].
 * Anti-windup: the integral stops growing while the output is saturated
 * in the direction the error is pushing (conditional integration).
 *
 * No default gains are provided; they must come from tuning on the real
 * tracker. compute() refuses to run until gains and limits are set.
 */
#ifndef HELIOGRID_PID_CONTROLLER_H
#define HELIOGRID_PID_CONTROLLER_H

#include <stdint.h>

class PIDController {
 public:
  PIDController();

  /// Sets tuning gains. All gains must be >= 0; otherwise the call is
  /// ignored and the controller stays unconfigured.
  void setGains(float kp, float ki, float kd);

  /// Sets output clamping range. Requires minOutput < maxOutput; otherwise
  /// the call is ignored.
  void setOutputLimits(float minOutput, float maxOutput);

  /// Clears internal state (integral, previous error).
  void reset();

  /// Computes the control output for `error` over `dtMs` milliseconds.
  /// Returns false (and leaves `output` unchanged) when the controller is
  /// not configured or dtMs is 0.
  bool compute(float error, uint32_t dtMs, float& output);

  bool isConfigured() const;

 private:
  float kp_;
  float ki_;
  float kd_;
  float outMin_;
  float outMax_;
  float integral_;   ///< Accumulated error * seconds
  float prevError_;  ///< Error from the previous compute()
  bool  hasPrev_;    ///< prevError_ is meaningful
  bool  gainsSet_;
  bool  limitsSet_;
};

#endif  // HELIOGRID_PID_CONTROLLER_H
