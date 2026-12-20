/**
 * @file    ServoMotor.cpp
 * @brief   ServoMotor implementation. Drives the pin only when attached in
 *          Hardware mode.
 */
#include "ServoMotor.h"

ServoMotor::ServoMotor(uint8_t pin, uint8_t minDeg, uint8_t maxDeg)
    : pin_(pin), minDeg_(minDeg), maxDeg_(maxDeg),
      commandedDeg_(Config::SERVO_HOME_DEG), hasCommand_(false),
      attached_(false) {}

bool ServoMotor::begin(ModuleMode requested) {
  status_.mode = Config::resolveMode(requested);
  // Mock: commands are recorded but never sent. Hardware: ready to attach.
  status_.initialized = (status_.mode != ModuleMode::Disabled);
  return status_.initialized;
}

bool ServoMotor::attach() {
  if (status_.mode != ModuleMode::Hardware || !status_.initialized) {
    return false;
  }
  if (!attached_) {
    // The Servo library starts at a 1500 us pulse (about 90 deg); the
    // commanded angle is written immediately after attaching.
    servo_.attach(pin_, Config::SERVO_MIN_PULSE_US, Config::SERVO_MAX_PULSE_US);
    servo_.write(commandedDeg_);
    attached_ = true;
  }
  return true;
}

void ServoMotor::detach() {
  if (attached_) {
    servo_.detach();
    attached_ = false;
  }
}

bool ServoMotor::isAttached() const { return attached_; }

void ServoMotor::setCommandedAngle(uint8_t angleDeg) {
  if (angleDeg < minDeg_) angleDeg = minDeg_;
  if (angleDeg > maxDeg_) angleDeg = maxDeg_;
  commandedDeg_ = angleDeg;
  hasCommand_   = true;
  if (attached_) {
    servo_.write(commandedDeg_);
  }
}

uint8_t ServoMotor::getCommandedAngle() const { return commandedDeg_; }

bool ServoMotor::hasCommand() const { return hasCommand_; }

uint8_t ServoMotor::minAngle() const { return minDeg_; }

uint8_t ServoMotor::maxAngle() const { return maxDeg_; }

uint8_t ServoMotor::pin() const { return pin_; }

const ModuleStatus& ServoMotor::status() const { return status_; }
