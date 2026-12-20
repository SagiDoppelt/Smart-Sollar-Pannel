/**
 * @file    ServoMotor.h
 * @brief   Wrapper for one MG90S servo (planned pan D9, tilt D10).
 *
 * Stores the COMMANDED angle (MG90S has no position feedback) and clamps it
 * to the configured limits. Only in ModuleMode::Hardware (which requires the
 * interlock) is the servo attached and a PWM signal generated.
 * Uses the Arduino Servo library (bundled with the IDE, uses Timer1).
 */
#ifndef HELIOGRID_SERVO_MOTOR_H
#define HELIOGRID_SERVO_MOTOR_H

#include <stdint.h>
#include <Servo.h>
#include "SystemState.h"

class ServoMotor {
 public:
  ServoMotor(uint8_t pin, uint8_t minDeg, uint8_t maxDeg);

  /// Applies the requested mode. Does NOT attach the servo.
  bool begin(ModuleMode requested);

  /// Attaches the servo and moves it to the commanded angle.
  /// Only works in Hardware mode; returns false otherwise.
  bool attach();

  /// Stops the PWM signal (servo goes limp).
  void detach();

  bool isAttached() const;

  /// Records the commanded angle (clamped to limits) and, if attached,
  /// sends it to the servo.
  void setCommandedAngle(uint8_t angleDeg);
  uint8_t getCommandedAngle() const;
  bool hasCommand() const;

  uint8_t minAngle() const;
  uint8_t maxAngle() const;
  uint8_t pin() const;
  const ModuleStatus& status() const;

 private:
  Servo        servo_;
  uint8_t      pin_;
  uint8_t      minDeg_;
  uint8_t      maxDeg_;
  uint8_t      commandedDeg_;
  bool         hasCommand_;
  bool         attached_;
  ModuleStatus status_;
};

#endif  // HELIOGRID_SERVO_MOTOR_H
