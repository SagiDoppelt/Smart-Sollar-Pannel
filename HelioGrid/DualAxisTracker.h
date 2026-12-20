/**
 * @file    DualAxisTracker.h
 * @brief   Dual-axis (pan/tilt) solar tracking coordinator.
 *
 * Each update:
 *   1. Splits the 4 filtered LDR readings into left/right and top/bottom
 *      halves.
 *   2. Axis error [%] = (sideA - sideB) * 100 / total light.
 *   3. Each axis PID turns its error into an angle step [deg].
 *   4. The new angle is clamped and sent to the servo (only physically
 *      moves when the servo runs in Hardware mode).
 * It holds position (and clears PID memory, so no integral is carried
 * over) when light data is invalid, an LDR looks stuck, or it is too dark.
 */
#ifndef HELIOGRID_DUAL_AXIS_TRACKER_H
#define HELIOGRID_DUAL_AXIS_TRACKER_H

#include <stdint.h>
#include "SystemState.h"
#include "ServoMotor.h"
#include "PIDController.h"

class DualAxisTracker {
 public:
  DualAxisTracker(ServoMotor& panServo, ServoMotor& tiltServo,
                  PIDController& panPid, PIDController& tiltPid);

  /// Configures both PIDs, sets servos to the home angle and attaches them
  /// (attach only succeeds when the servos run in Hardware mode).
  bool begin(ModuleMode requested);

  /// One tracking step: light -> axis errors -> PID -> servo commands.
  void update(const LightState& light, TrackingState& out, uint32_t nowMs);

  /// Stops tracking: holds the current position and clears PID memory.
  void stop(TrackingState& out);

  const ModuleStatus& status() const;

  /// Pure calculation, public so it can be tested on its own.
  /// panErrPct > 0: more light on the RIGHT. tiltErrPct > 0: more on TOP.
  /// Returns false if it is too dark to track.
  static bool computeAxisErrors(const LightState& light, int16_t& panErrPct,
                                int16_t& tiltErrPct);

 private:
  void stepAxis(PIDController& pid, int16_t errorPct, uint32_t dtMs,
                int8_t direction, float& angle, ServoMotor& servo);
  void publish(TrackingState& out) const;

  ServoMotor&    panServo_;
  ServoMotor&    tiltServo_;
  PIDController& panPid_;
  PIDController& tiltPid_;
  ModuleStatus   status_;
  float          panAngle_;      ///< Fractional angle, accumulates small steps
  float          tiltAngle_;
  uint32_t       lastUpdateMs_;
  bool           hasLastUpdate_;
};

#endif  // HELIOGRID_DUAL_AXIS_TRACKER_H
