/**
 * @file    DualAxisTracker.cpp
 * @brief   DualAxisTracker implementation.
 */
#include "DualAxisTracker.h"

DualAxisTracker::DualAxisTracker(ServoMotor& panServo, ServoMotor& tiltServo,
                                 PIDController& panPid,
                                 PIDController& tiltPid)
    : panServo_(panServo), tiltServo_(tiltServo),
      panPid_(panPid), tiltPid_(tiltPid),
      panAngle_(Config::SERVO_HOME_DEG), tiltAngle_(Config::SERVO_HOME_DEG),
      lastUpdateMs_(0), hasLastUpdate_(false) {}

bool DualAxisTracker::begin(ModuleMode requested) {
  status_.mode = Config::resolveMode(requested);
  if (status_.mode == ModuleMode::Disabled) {
    status_.initialized = false;
    return false;
  }

  panPid_.setGains(Config::PID_PAN_KP, Config::PID_PAN_KI, Config::PID_PAN_KD);
  tiltPid_.setGains(Config::PID_TILT_KP, Config::PID_TILT_KI,
                    Config::PID_TILT_KD);
  panPid_.setOutputLimits(-Config::TRACK_MAX_STEP_DEG,
                          Config::TRACK_MAX_STEP_DEG);
  tiltPid_.setOutputLimits(-Config::TRACK_MAX_STEP_DEG,
                           Config::TRACK_MAX_STEP_DEG);
  panPid_.reset();
  tiltPid_.reset();

  panAngle_  = Config::SERVO_HOME_DEG;
  tiltAngle_ = Config::SERVO_HOME_DEG;
  panServo_.setCommandedAngle(Config::SERVO_HOME_DEG);
  tiltServo_.setCommandedAngle(Config::SERVO_HOME_DEG);

  // Physically attaches only if the servos run in Hardware mode.
  panServo_.attach();
  tiltServo_.attach();

  hasLastUpdate_      = false;
  status_.initialized = panPid_.isConfigured() && tiltPid_.isConfigured();
  return status_.initialized;
}

bool DualAxisTracker::computeAxisErrors(const LightState& light,
                                        int16_t& panErrPct,
                                        int16_t& tiltErrPct) {
  // Uses the moving-average values (LightSensors), not the raw samples.
  const uint32_t tl = light.filtered[0];  // top-left
  const uint32_t tr = light.filtered[1];  // top-right
  const uint32_t bl = light.filtered[2];  // bottom-left
  const uint32_t br = light.filtered[3];  // bottom-right

  const uint32_t total = tl + tr + bl + br;
  if (total < Config::TRACK_MIN_TOTAL_LIGHT) {
    return false;  // Too dark: nothing reliable to follow.
  }

  const int32_t left   = static_cast<int32_t>(tl + bl);
  const int32_t right  = static_cast<int32_t>(tr + br);
  const int32_t top    = static_cast<int32_t>(tl + tr);
  const int32_t bottom = static_cast<int32_t>(bl + br);

  int32_t pan  = (right - left) * 100 / static_cast<int32_t>(total);
  int32_t tilt = (top - bottom) * 100 / static_cast<int32_t>(total);

  // Dead-band: small differences are noise, treat them as "aligned".
  if (pan > -Config::TRACK_DEADBAND_PCT && pan < Config::TRACK_DEADBAND_PCT) pan = 0;
  if (tilt > -Config::TRACK_DEADBAND_PCT && tilt < Config::TRACK_DEADBAND_PCT) tilt = 0;

  panErrPct  = static_cast<int16_t>(pan);
  tiltErrPct = static_cast<int16_t>(tilt);
  return true;
}

void DualAxisTracker::stepAxis(PIDController& pid, int16_t errorPct,
                               uint32_t dtMs, int8_t direction, float& angle,
                               ServoMotor& servo) {
  float stepDeg = 0.0f;
  if (!pid.compute(static_cast<float>(errorPct), dtMs, stepDeg)) {
    return;  // No valid PID output: hold.
  }
  angle += static_cast<float>(direction) * stepDeg;

  const float lo = static_cast<float>(servo.minAngle());
  const float hi = static_cast<float>(servo.maxAngle());
  if (angle < lo) angle = lo;
  if (angle > hi) angle = hi;

  servo.setCommandedAngle(static_cast<uint8_t>(angle + 0.5f));  // round
}

void DualAxisTracker::update(const LightState& light, TrackingState& out,
                             uint32_t nowMs) {
  if (!status_.active()) {
    return;
  }

  int16_t panErr  = 0;
  int16_t tiltErr = 0;
  if (!light.valid || light.faultMask != 0 ||
      !computeAxisErrors(light, panErr, tiltErr)) {
    // No usable light data (missing, a stuck LDR, or too dark): hold
    // position, clear PID memory, restart timing next time.
    panPid_.reset();
    tiltPid_.reset();
    out.errorValid = false;
    hasLastUpdate_ = false;
    publish(out);
    return;
  }

  out.panError    = panErr;
  out.tiltError   = tiltErr;
  out.errorValid  = true;
  out.timestampMs = nowMs;

  if (hasLastUpdate_) {
    const uint32_t dtMs = nowMs - lastUpdateMs_;  // rollover-safe
    stepAxis(panPid_, panErr, dtMs, Config::PAN_DIRECTION, panAngle_,
             panServo_);
    stepAxis(tiltPid_, tiltErr, dtMs, Config::TILT_DIRECTION, tiltAngle_,
             tiltServo_);
  }
  lastUpdateMs_  = nowMs;
  hasLastUpdate_ = true;
  publish(out);
}

void DualAxisTracker::stop(TrackingState& out) {
  panPid_.reset();
  tiltPid_.reset();
  hasLastUpdate_ = false;
  out.errorValid = false;
  publish(out);
}

void DualAxisTracker::publish(TrackingState& out) const {
  out.panCommand.angleDeg  = panServo_.getCommandedAngle();
  out.panCommand.valid     = panServo_.hasCommand();
  out.tiltCommand.angleDeg = tiltServo_.getCommandedAngle();
  out.tiltCommand.valid    = tiltServo_.hasCommand();
  out.actuatorsEnabled = panServo_.isAttached() && tiltServo_.isAttached();
}

const ModuleStatus& DualAxisTracker::status() const { return status_; }
