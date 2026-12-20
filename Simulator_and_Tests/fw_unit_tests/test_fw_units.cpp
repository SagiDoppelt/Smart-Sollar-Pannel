/**
 * @file    test_fw_units.cpp
 * @brief   Unit tests of the REAL firmware modules (HelioGrid/ .cpp files),
 *          compiled for the PC with g++ against the mocks in ../mocks.
 *
 * Nothing here is a copy of firmware logic: each test drives the firmware
 * class through its public interface and checks the result. Hardware access
 * (analogRead, digitalWrite, I2C, Servo, Serial) goes to software mocks.
 *
 * Build: see run_all_tests.ps1 (defines HG_TEST_ONLY_FORCE_HARDWARE_ACCESS
 * so the Hardware-mode code paths can be tested against the mocks).
 */
#include <stdlib.h>
#include <string>
#include <vector>

#include "Arduino.h"
#include "Wire.h"
#include "hgtest.h"

#include "BatteryMonitor.h"
#include "Config.h"
#include "Display.h"
#include "DualAxisTracker.h"
#include "EnergyManager.h"
#include "LightSensors.h"
#include "LoadControl.h"
#include "PIDController.h"
#include "PowerSensors.h"
#include "Scheduler.h"
#include "ServoMotor.h"
#include "SourceControl.h"
#include "SystemState.h"
#include "Telemetry.h"

static_assert(Config::HARDWARE_ACCESS_ENABLED,
              "unit tests must be built with HG_TEST_ONLY_FORCE_HARDWARE_ACCESS");

// ---------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------
static void freshMocks() {
  mock::resetPins();
  mock::wireReset();
  mock::setMillis(0);
  Serial.clear();
}

/// LightState whose raw AND filtered values are the given four numbers.
static LightState lightOf(uint16_t tl, uint16_t tr, uint16_t bl, uint16_t br) {
  LightState l;
  const uint16_t v[4] = {tl, tr, bl, br};
  for (int i = 0; i < 4; ++i) { l.raw[i] = v[i]; l.filtered[i] = v[i]; }
  l.valid = true;
  l.faultMask = 0;
  return l;
}

static AxisCommand axis(uint8_t deg) {
  AxisCommand a;
  a.angleDeg = deg;
  a.valid = true;
  return a;
}

static PowerChannel chan(int32_t mV, int32_t mA, int32_t mW) {
  PowerChannel c;
  c.busVoltage_mV = mV; c.current_mA = mA; c.power_mW = mW; c.valid = true;
  return c;
}

static std::vector<std::string> splitCsv(const std::string& line) {
  std::vector<std::string> out;
  std::string cur;
  for (char c : line) {
    if (c == ',') { out.push_back(cur); cur.clear(); }
    else cur += c;
  }
  out.push_back(cur);
  return out;
}

/// Firmware objects wired exactly like HelioGrid.ino.
struct Rig {
  ServoMotor pan{Config::PIN_SERVO_PAN, Config::SERVO_PAN_MIN_DEG, Config::SERVO_PAN_MAX_DEG};
  ServoMotor tilt{Config::PIN_SERVO_TILT, Config::SERVO_TILT_MIN_DEG, Config::SERVO_TILT_MAX_DEG};
  PIDController panPid, tiltPid;
  DualAxisTracker tracker{pan, tilt, panPid, tiltPid};
  void begin(ModuleMode servoMode) {
    pan.begin(servoMode);
    tilt.begin(servoMode);
    tracker.begin(ModuleMode::Mock);
  }
};

// ===========================================================================
// FW-01  Reading four LDR values
// ===========================================================================
static void fw01_ldr_read() {
  freshMocks();
  LightSensors ls;
  LightState st;
  // Hardware mode: values come from analogRead on A0..A3, in channel order.
  CHECK(ls.begin(ModuleMode::Hardware));
  mock::analog[A0] = 100; mock::analog[A1] = 200;
  mock::analog[A2] = 300; mock::analog[A3] = 400;
  ls.update(st, 1234);
  CHECK(st.valid);
  CHECK_EQ(st.raw[0], 100); CHECK_EQ(st.raw[1], 200);
  CHECK_EQ(st.raw[2], 300); CHECK_EQ(st.raw[3], 400);
  CHECK_EQ(st.timestampMs, 1234);
  CHECK_EQ(mock::analogReads, 4);

  // Mock mode: injected values, no analogRead at all.
  LightSensors m;
  LightState s2;
  CHECK(m.begin(ModuleMode::Mock));
  m.setMockReading(0, 10); m.setMockReading(1, 20);
  m.setMockReading(2, 30); m.setMockReading(3, 2000);  // clamped to 1023
  m.setMockReading(7, 999);                            // ignored
  const uint32_t readsBefore = mock::analogReads;
  m.update(s2, 5);
  CHECK_EQ(mock::analogReads, readsBefore);
  CHECK_EQ(s2.raw[0], 10); CHECK_EQ(s2.raw[3], 1023);

  // Disabled: produces nothing, state stays invalid.
  LightSensors d;
  LightState s3;
  CHECK(!d.begin(ModuleMode::Disabled));
  d.update(s3, 5);
  CHECK(!s3.valid);
}

// ===========================================================================
// FW-02  Moving average (circular buffer)
// ===========================================================================
static void fw02_moving_average() {
  freshMocks();
  LightSensors ls;
  LightState st;
  ls.begin(ModuleMode::Mock);
  CHECK_EQ(Config::LDR_FILTER_WINDOW, 4);

  // Partly filled window: average of the samples so far.
  ls.setMockReading(0, 100); ls.update(st, 0);
  CHECK_EQ(st.filtered[0], 100);
  ls.setMockReading(0, 200); ls.update(st, 50);
  CHECK_EQ(st.filtered[0], 150);
  ls.setMockReading(0, 300); ls.update(st, 100);
  CHECK_EQ(st.filtered[0], 200);
  ls.setMockReading(0, 401); ls.update(st, 150);
  CHECK_EQ(st.filtered[0], 250);           // (100+200+300+401)/4 = 250.25
  CHECK_EQ(st.raw[0], 401);                // raw is not filtered

  // Window full: the oldest sample (100) drops out.
  ls.setMockReading(0, 500); ls.update(st, 200);
  CHECK_EQ(st.filtered[0], 350);           // (200+300+401+500)/4 = 350.25

  // Many samples: the circular index wraps many times without drift.
  ls.setMockReading(0, 777);
  for (int i = 0; i < 1000; ++i) ls.update(st, 250 + 50 * i);
  CHECK_EQ(st.filtered[0], 777);

  // Step response: needs exactly WINDOW samples to settle.
  ls.setMockReading(0, 0);
  ls.update(st, 0); CHECK_EQ(st.filtered[0], 583);  // (777*3+0)/4 = 582.75
  ls.update(st, 0); ls.update(st, 0); CHECK(st.filtered[0] > 0);
  ls.update(st, 0); CHECK_EQ(st.filtered[0], 0);

  // Extreme values: 1023 on every sample, no overflow of the 16-bit sum.
  for (int c = 0; c < 4; ++c) ls.setMockReading(static_cast<uint8_t>(c), 1023);
  for (int i = 0; i < 10; ++i) ls.update(st, 0);
  for (int c = 0; c < 4; ++c) CHECK_EQ(st.filtered[c], 1023);

  // resetFilter / begin() empty the window.
  ls.resetFilter();
  ls.setMockReading(0, 40); ls.update(st, 0);
  CHECK_EQ(st.filtered[0], 40);

  // Noise reduction: alternating +-40 around 500 is reduced to 0 ripple.
  ls.resetFilter();
  for (int i = 0; i < 20; ++i) {
    ls.setMockReading(0, (i % 2) ? 540 : 460);
    ls.update(st, 0);
  }
  CHECK_EQ(st.filtered[0], 500);
}

// ===========================================================================
// FW-03  Horizontal and vertical error calculation
// ===========================================================================
static void fw03_axis_errors() {
  int16_t pan = 99, tilt = 99;
  // Balanced light: no error.
  CHECK(DualAxisTracker::computeAxisErrors(lightOf(500, 500, 500, 500), pan, tilt));
  CHECK_EQ(pan, 0); CHECK_EQ(tilt, 0);
  // More light on the RIGHT: pan > 0. (300+300-100-100)*100/800 = 50.
  CHECK(DualAxisTracker::computeAxisErrors(lightOf(100, 300, 100, 300), pan, tilt));
  CHECK_EQ(pan, 50); CHECK_EQ(tilt, 0);
  // More light on the LEFT: pan < 0.
  CHECK(DualAxisTracker::computeAxisErrors(lightOf(300, 100, 300, 100), pan, tilt));
  CHECK_EQ(pan, -50);
  // More light on TOP: tilt > 0.
  CHECK(DualAxisTracker::computeAxisErrors(lightOf(300, 300, 100, 100), pan, tilt));
  CHECK_EQ(tilt, 50); CHECK_EQ(pan, 0);
  // Diagonal: only top-right lit -> both axes +100 (extreme).
  CHECK(DualAxisTracker::computeAxisErrors(lightOf(0, 1023, 0, 0), pan, tilt));
  CHECK_EQ(pan, 100); CHECK_EQ(tilt, 100);
  // Only bottom-left lit -> both -100.
  CHECK(DualAxisTracker::computeAxisErrors(lightOf(0, 0, 1023, 0), pan, tilt));
  CHECK_EQ(pan, -100); CHECK_EQ(tilt, -100);
  // Integer truncation toward zero: (520-480)*100/1000 = 4.
  CHECK(DualAxisTracker::computeAxisErrors(lightOf(240, 260, 240, 260), pan, tilt));
  CHECK_EQ(pan, 4);
  // All saturated: no error, still trackable.
  CHECK(DualAxisTracker::computeAxisErrors(lightOf(1023, 1023, 1023, 1023), pan, tilt));
  CHECK_EQ(pan, 0); CHECK_EQ(tilt, 0);
  // The tracker uses FILTERED values, not raw ones.
  LightState l = lightOf(500, 500, 500, 500);
  l.raw[1] = 1000; l.raw[3] = 1000;     // raw says "right", filtered says balanced
  CHECK(DualAxisTracker::computeAxisErrors(l, pan, tilt));
  CHECK_EQ(pan, 0);
}

// ===========================================================================
// FW-04  Darkness detection
// ===========================================================================
static void fw04_darkness() {
  freshMocks();
  int16_t pan = 0, tilt = 0;
  // TRACK_MIN_TOTAL_LIGHT = 200: total 199 is dark, 200 is not.
  CHECK(!DualAxisTracker::computeAxisErrors(lightOf(50, 50, 50, 49), pan, tilt));
  CHECK(DualAxisTracker::computeAxisErrors(lightOf(50, 50, 50, 50), pan, tilt));
  CHECK(!DualAxisTracker::computeAxisErrors(lightOf(0, 0, 0, 0), pan, tilt));

  // In the tracker: darkness holds the position and invalidates the error.
  Rig r;
  r.begin(ModuleMode::Mock);
  TrackingState ts;
  r.tracker.update(lightOf(100, 400, 100, 400), ts, 0);
  r.tracker.update(lightOf(100, 400, 100, 400), ts, 50);
  const uint8_t panBefore = ts.panCommand.angleDeg;
  CHECK(ts.errorValid);
  CHECK(panBefore != 90);                       // it moved
  for (uint32_t t = 100; t < 3000; t += 50) r.tracker.update(lightOf(10, 30, 10, 30), ts, t);
  CHECK(!ts.errorValid);
  CHECK_EQ(ts.panCommand.angleDeg, panBefore);  // held
  // Invalid light data: same behaviour.
  LightState bad = lightOf(100, 400, 100, 400);
  bad.valid = false;
  r.tracker.update(bad, ts, 3050);
  CHECK(!ts.errorValid);
  CHECK_EQ(ts.panCommand.angleDeg, panBefore);
}

// ===========================================================================
// FW-05  PID controller
// ===========================================================================
static void fw05_pid() {
  PIDController pid;
  float out = 123.0f;
  // Not configured: refuses, output untouched.
  CHECK(!pid.compute(10.0f, 50, out));
  CHECK_EQ(out, 123.0f);
  pid.setGains(-1.0f, 0.0f, 0.0f);              // negative gain rejected
  CHECK(!pid.isConfigured());
  pid.setGains(0.5f, 0.0f, 0.0f);
  pid.setOutputLimits(5.0f, -5.0f);             // inverted range rejected
  CHECK(!pid.isConfigured());
  pid.setOutputLimits(-100.0f, 100.0f);
  CHECK(pid.isConfigured());
  CHECK(!pid.compute(10.0f, 0, out));           // dt = 0 refused

  // P only: output = Kp * e.
  CHECK(pid.compute(10.0f, 50, out));
  CHECK_NEAR(out, 5.0, 1e-6);
  CHECK(pid.compute(-4.0f, 50, out));
  CHECK_NEAR(out, -2.0, 1e-6);

  // I only: integral of e*dt. 10 % for 0.5 s with Ki=2 -> 2*10*0.5 = 10.
  PIDController i;
  i.setGains(0.0f, 2.0f, 0.0f);
  i.setOutputLimits(-100.0f, 100.0f);
  for (int k = 0; k < 10; ++k) i.compute(10.0f, 50, out);
  CHECK_NEAR(out, 10.0, 1e-4);
  i.reset();
  i.compute(10.0f, 50, out);
  CHECK_NEAR(out, 1.0, 1e-5);                   // reset cleared the integral

  // D only: first call has no history -> 0; then Kd*(de/dt).
  PIDController d;
  d.setGains(0.0f, 0.0f, 0.1f);
  d.setOutputLimits(-100.0f, 100.0f);
  d.compute(0.0f, 50, out);
  CHECK_NEAR(out, 0.0, 1e-6);
  d.compute(5.0f, 50, out);                     // 0.1 * 5 / 0.05 = 10
  CHECK_NEAR(out, 10.0, 1e-4);
  d.compute(5.0f, 50, out);                     // constant error -> 0
  CHECK_NEAR(out, 0.0, 1e-4);

  // Full PID with real dt (100 ms): Kp=1,Ki=1,Kd=1, e: 2 then 4.
  PIDController f;
  f.setGains(1.0f, 1.0f, 1.0f);
  f.setOutputLimits(-1000.0f, 1000.0f);
  f.compute(2.0f, 100, out);                    // 2 + 1*0.2 + 0 = 2.2
  CHECK_NEAR(out, 2.2, 1e-5);
  f.compute(4.0f, 100, out);                    // 4 + (0.2+0.4) + 2/0.1 = 24.6
  CHECK_NEAR(out, 24.6, 1e-4);
}

// ===========================================================================
// FW-06  Anti-windup and output limit
// ===========================================================================
static void fw06_antiwindup() {
  PIDController pid;
  float out = 0.0f;
  pid.setGains(0.1f, 1.0f, 0.0f);
  pid.setOutputLimits(-2.0f, 2.0f);

  // Large error for 10 s: output stays clamped at +2.
  for (int k = 0; k < 200; ++k) {
    pid.compute(100.0f, 50, out);
    CHECK(out <= 2.0f && out >= -2.0f);
  }
  CHECK_NEAR(out, 2.0, 1e-6);
  // Error reverses: with anti-windup the output leaves +2 at once.
  // (Without it, the integral would hold ~1000 %*s and stay saturated for
  // many seconds.)
  pid.compute(-20.0f, 50, out);
  CHECK(out < 2.0f);
  int steps = 0;
  while (out > 0.0f && steps < 400) { pid.compute(-20.0f, 50, out); ++steps; }
  CHECK(steps < 40);                            // < 2 s to cross zero

  // Negative saturation symmetric.
  PIDController n;
  n.setGains(0.1f, 1.0f, 0.0f);
  n.setOutputLimits(-2.0f, 2.0f);
  for (int k = 0; k < 200; ++k) n.compute(-100.0f, 50, out);
  CHECK_NEAR(out, -2.0, 1e-6);
  n.compute(20.0f, 50, out);
  CHECK(out > -2.0f);

  // Extreme input: huge error and huge dt -> still clamped, no NaN.
  PIDController x;
  x.setGains(1.0f, 1.0f, 1.0f);
  x.setOutputLimits(-2.0f, 2.0f);
  x.compute(1e6f, 4000000000UL, out);
  CHECK(out == 2.0f);
  x.compute(-1e6f, 1, out);
  CHECK(out == -2.0f);
}

// ===========================================================================
// FW-07  Dead zone and jitter prevention
// ===========================================================================
static void fw07_deadzone() {
  freshMocks();
  int16_t pan = 0, tilt = 0;
  // |e| < 3 % becomes 0; 3 % is kept. (530-470)/1000*100 = 6 -> kept.
  CHECK(DualAxisTracker::computeAxisErrors(lightOf(245, 255, 245, 255), pan, tilt));
  CHECK_EQ(pan, 0);                             // 2 % -> 0
  CHECK(DualAxisTracker::computeAxisErrors(lightOf(242, 258, 242, 258), pan, tilt));
  CHECK_EQ(pan, 3);                             // exactly 3 % kept
  CHECK(DualAxisTracker::computeAxisErrors(lightOf(258, 242, 258, 242), pan, tilt));
  CHECK_EQ(pan, -3);

  // Noise of +-2 % around balance for 10 s: the servo command never moves.
  Rig r;
  r.begin(ModuleMode::Mock);
  TrackingState ts;
  srand(7);
  int changes = 0;
  uint8_t last = 90;
  for (uint32_t t = 0; t < 10000; t += 50) {
    const int n = (rand() % 9) - 4;             // -4..4 counts of 250 = 2 %
    r.tracker.update(lightOf(static_cast<uint16_t>(250 - n), static_cast<uint16_t>(250 + n),
                             static_cast<uint16_t>(250 - n), static_cast<uint16_t>(250 + n)), ts, t);
    if (ts.panCommand.angleDeg != last) { ++changes; last = ts.panCommand.angleDeg; }
  }
  CHECK_EQ(changes, 0);
  CHECK_EQ(ts.panCommand.angleDeg, 90);
}

// ===========================================================================
// FW-08  Servo angle limits
// ===========================================================================
static void fw08_servo_limits() {
  freshMocks();
  ServoMotor s(9, 10, 170);
  s.begin(ModuleMode::Mock);
  s.setCommandedAngle(0);   CHECK_EQ(s.getCommandedAngle(), 10);
  s.setCommandedAngle(255); CHECK_EQ(s.getCommandedAngle(), 170);
  s.setCommandedAngle(90);  CHECK_EQ(s.getCommandedAngle(), 90);
  CHECK(!s.attach());                           // Mock never attaches
  CHECK(!s.isAttached());

  // Hardware mode: attach writes the commanded angle; later writes follow.
  ServoMotor h(9, 10, 170);
  h.begin(ModuleMode::Hardware);
  h.setCommandedAngle(45);
  CHECK(h.attach());
  CHECK(h.isAttached());
  h.setCommandedAngle(200);
  CHECK_EQ(h.getCommandedAngle(), 170);
  h.detach();
  CHECK(!h.isAttached());

  // Disabled servo refuses attach.
  ServoMotor dis(9, 10, 170);
  dis.begin(ModuleMode::Disabled);
  CHECK(!dis.attach());

  // Tracker driven far to one side stops at the limit, never beyond.
  Rig r;
  r.begin(ModuleMode::Mock);
  TrackingState ts;
  for (uint32_t t = 0; t < 20000; t += 50) r.tracker.update(lightOf(0, 1000, 0, 1000), ts, t);
  CHECK_EQ(ts.panCommand.angleDeg, Config::SERVO_PAN_MAX_DEG);
  for (uint32_t t = 20000; t < 40000; t += 50) r.tracker.update(lightOf(1000, 0, 1000, 0), ts, t);
  CHECK_EQ(ts.panCommand.angleDeg, Config::SERVO_PAN_MIN_DEG);
  // Tilt limits too.
  for (uint32_t t = 40000; t < 60000; t += 50) r.tracker.update(lightOf(1000, 1000, 0, 0), ts, t);
  CHECK_EQ(ts.tiltCommand.angleDeg, Config::SERVO_TILT_MAX_DEG);
  // Max step per update = TRACK_MAX_STEP_DEG (2 deg): from 170, 1 update
  // toward the other side moves at most 2 deg.
  Rig q;
  q.begin(ModuleMode::Mock);
  q.tracker.update(lightOf(0, 1000, 0, 1000), ts, 0);
  q.tracker.update(lightOf(0, 1000, 0, 1000), ts, 50);
  CHECK(ts.panCommand.angleDeg <= 92 && ts.panCommand.angleDeg >= 91);
}

// ===========================================================================
// FW-09  Timing with millis()
// ===========================================================================
static void fw09_timing() {
  PeriodicTask t(50);
  t.start(1000);
  CHECK(!t.isDue(1000));
  CHECK(!t.isDue(1049));
  CHECK(t.isDue(1050));
  CHECK(!t.isDue(1051));                        // re-armed from 1050
  CHECK(t.isDue(1100));
  // Late run (loop was busy): fixed-delay, re-armed from the late time.
  CHECK(t.isDue(1180));
  CHECK(!t.isDue(1229));
  CHECK(t.isDue(1230));

  // millis() rollover at 2^32 (~49.7 days).
  PeriodicTask w(1000);
  w.start(0xFFFFFF00UL);                        // 256 ms before the wrap
  CHECK(!w.isDue(0xFFFFFFFFUL));
  CHECK(!w.isDue(0x000002E7UL));                // 999 ms elapsed across wrap
  CHECK(w.isDue(0x000002E8UL));                 // 1000 ms elapsed
  CHECK_EQ(w.interval(), 1000);

  // Tracker dt across rollover: still a normal small step.
  freshMocks();
  Rig r;
  r.begin(ModuleMode::Mock);
  TrackingState ts;
  r.tracker.update(lightOf(100, 400, 100, 400), ts, 0xFFFFFFE0UL);
  r.tracker.update(lightOf(100, 400, 100, 400), ts, 0x00000012UL);  // dt=50
  CHECK(ts.panCommand.angleDeg >= 91 && ts.panCommand.angleDeg <= 92);
}

// ===========================================================================
// FW-10  INA219 readings (fake chip on the mock I2C bus)
// ===========================================================================
static void fw10_ina219() {
  freshMocks();
  mock::ina[0].present = true;
  mock::ina[1].present = true;
  PowerSensors ps;
  PowerState st;
  CHECK(ps.begin(ModuleMode::Hardware));
  // The driver wrote configuration and calibration into both chips.
  CHECK_EQ(mock::ina[0].reg[0], Config::INA219_CONFIG_VALUE);
  CHECK_EQ(mock::ina[0].reg[5], Config::INA219_CALIBRATION);
  CHECK_EQ(mock::ina[1].reg[5], Config::INA219_CALIBRATION);
  CHECK(ps.solarPresent() && ps.loadPresent());

  mock::ina219SetPhysical(0, 6000, 150);        // 6.000 V, 150 mA, 900 mW
  mock::ina219SetPhysical(1, 3700, 100);        // 3.700 V, 100 mA, 370 mW
  ps.update(st, 777);
  CHECK(st.solar.valid && st.load.valid);
  CHECK_EQ(st.solar.busVoltage_mV, 6000);
  CHECK_EQ(st.solar.current_mA, 150);
  CHECK_EQ(st.solar.power_mW, 900);
  CHECK_EQ(st.load.busVoltage_mV, 3700);
  CHECK_EQ(st.load.power_mW, 370);
  CHECK_EQ(st.solar.timestampMs, 777);

  // Raw decoding details: 4 mV/bit bus, 0.1 mA/bit signed current
  // truncated toward zero, 2 mW/bit power.
  mock::ina219SetRaw(0, static_cast<uint16_t>((1234 << 3) | 2), -1239, 77);
  ps.update(st, 800);
  CHECK_EQ(st.solar.busVoltage_mV, 4936);
  CHECK_EQ(st.solar.current_mA, -123);          // -123.9 -> -123
  CHECK_EQ(st.solar.power_mW, 154);

  // Maximum values the 32 V range can report.
  mock::ina219SetRaw(0, static_cast<uint16_t>(0xFFF8 | 2), 32767, 65535);
  ps.update(st, 900);
  CHECK_EQ(st.solar.busVoltage_mV, 32764);
  CHECK_EQ(st.solar.current_mA, 3276);
  CHECK_EQ(st.solar.power_mW, 131070);

  // OVF bit (bit 0 of bus register): reading rejected as invalid.
  mock::ina219SetRaw(0, static_cast<uint16_t>((1000 << 3) | 1), 10, 10);
  ps.update(st, 1000);
  CHECK(!st.solar.valid);
  CHECK(st.load.valid);                         // the other channel unaffected

  // Mock mode: Config defaults, then injected values, then "no answer".
  PowerSensors m;
  PowerState ms;
  m.begin(ModuleMode::Mock);
  m.update(ms, 0);
  CHECK_EQ(ms.solar.busVoltage_mV, Config::MOCK_SOLAR_MV);
  CHECK_EQ(ms.solar.power_mW, Config::MOCK_SOLAR_MV * Config::MOCK_SOLAR_MA / 1000);
  m.setMockReading(true, 5000, 200);
  m.setMockReading(false, 3600, -50);           // battery charging (neg. current)
  m.update(ms, 10);
  CHECK_EQ(ms.solar.power_mW, 1000);
  CHECK_EQ(ms.load.current_mA, -50);
  CHECK_EQ(ms.load.power_mW, 180);              // magnitude, like the chip
  m.setMockReading(true, 0, 0, false);
  m.update(ms, 20);
  CHECK(!ms.solar.valid);
  CHECK(ms.load.valid);
}

// ===========================================================================
// FW-11  Battery / energy state machine (voltage bands with hysteresis)
// ===========================================================================
static void fw11_battery_states() {
  using BL = BatteryLevel;
  // First classification (previous Unknown): plain bands.
  CHECK(BatteryMonitor::classify(3100, BL::Unknown) == BL::Critical);
  CHECK(BatteryMonitor::classify(3199, BL::Unknown) == BL::Critical);
  CHECK(BatteryMonitor::classify(3200, BL::Unknown) == BL::Low);
  CHECK(BatteryMonitor::classify(3399, BL::Unknown) == BL::Low);
  CHECK(BatteryMonitor::classify(3400, BL::Unknown) == BL::Normal);
  CHECK(BatteryMonitor::classify(4049, BL::Unknown) == BL::Normal);
  CHECK(BatteryMonitor::classify(4050, BL::Unknown) == BL::Full);
  // Falling: immediate.
  CHECK(BatteryMonitor::classify(3399, BL::Normal) == BL::Low);
  CHECK(BatteryMonitor::classify(3199, BL::Low) == BL::Critical);
  CHECK(BatteryMonitor::classify(3100, BL::Full) == BL::Critical);
  // Rising: only after +100 mV hysteresis.
  CHECK(BatteryMonitor::classify(3450, BL::Low) == BL::Low);
  CHECK(BatteryMonitor::classify(3499, BL::Low) == BL::Low);
  CHECK(BatteryMonitor::classify(3500, BL::Low) == BL::Normal);
  CHECK(BatteryMonitor::classify(3299, BL::Critical) == BL::Critical);
  CHECK(BatteryMonitor::classify(3300, BL::Critical) == BL::Low);
  CHECK(BatteryMonitor::classify(4100, BL::Normal) == BL::Normal);
  CHECK(BatteryMonitor::classify(4150, BL::Normal) == BL::Full);
  // Big jump up from Critical goes straight to the right band.
  CHECK(BatteryMonitor::classify(3600, BL::Critical) == BL::Normal);
  // Extreme / invalid-looking values do not crash and give a band.
  CHECK(BatteryMonitor::classify(-5, BL::Unknown) == BL::Critical);
  CHECK(BatteryMonitor::classify(40000, BL::Unknown) == BL::Full);

  // Module: uses the load INA219 bus voltage; invalid -> Unknown.
  BatteryMonitor bm;
  bm.begin(ModuleMode::Mock);
  PowerState p;
  BatteryState b;
  p.load.valid = true; p.load.busVoltage_mV = 3700;
  bm.update(p, b, 100);
  CHECK(b.voltageValid);
  CHECK_EQ(b.voltage_mV, 3700);
  CHECK(b.level == BL::Normal);
  p.load.valid = false;
  bm.update(p, b, 200);
  CHECK(!b.voltageValid);
  CHECK(b.level == BL::Unknown);
}

// ===========================================================================
// FW-12  Load shedding and hysteresis
// ===========================================================================
static void fw12_load_shedding() {
  freshMocks();
  EnergyManager em;
  BatteryMonitor bm;
  em.begin(ModuleMode::Mock);
  bm.begin(ModuleMode::Mock);
  PowerState p;
  BatteryState b;
  EnergyState e;
  p.solar.valid = true; p.solar.power_mW = 0;
  p.load.valid = true;  p.load.power_mW = 300;

  struct Step { int32_t mv; OutputCommand crit; OutputCommand sec; };
  // Discharge then recharge. Note the hysteresis: on the way up, secondary
  // load comes back only at 3500 mV, critical only at 3300 mV.
  const Step seq[] = {
      {3800, OutputCommand::On,  OutputCommand::On},
      {3399, OutputCommand::On,  OutputCommand::Off},   // Low: shed secondary
      {3199, OutputCommand::Off, OutputCommand::Off},   // Critical: shed all
      {3250, OutputCommand::Off, OutputCommand::Off},   // still Critical
      {3299, OutputCommand::Off, OutputCommand::Off},
      {3300, OutputCommand::On,  OutputCommand::Off},   // Low again
      {3450, OutputCommand::On,  OutputCommand::Off},   // still Low
      {3500, OutputCommand::On,  OutputCommand::On},    // Normal
      {4200, OutputCommand::On,  OutputCommand::On},    // Full: both on
  };
  uint32_t t = 0;
  for (const Step& s : seq) {
    p.load.busVoltage_mV = s.mv;
    bm.update(p, b, t);
    em.update(p, b, e, t);
    CHECK(e.commandsValid);
    CHECK(e.criticalLoadCommand == s.crit);
    CHECK(e.secondaryLoadCommand == s.sec);
    t += 500;
  }

  // LoadControl in Hardware mode drives the pins with the configured
  // polarity (active HIGH): ON -> HIGH, OFF -> LOW. Pins set to OFF before
  // becoming outputs (no glitch at start-up).
  freshMocks();
  mock::pinLevel[5] = HIGH;                     // garbage before begin
  LoadControl lc;
  CHECK(lc.begin(ModuleMode::Hardware));
  CHECK_EQ(mock::pinLevel[Config::PIN_CRITICAL_LOAD_MOSFET], LOW);
  CHECK(mock::pinIsOutput[Config::PIN_CRITICAL_LOAD_MOSFET]);
  CHECK(mock::pinIsOutput[Config::PIN_SECONDARY_LOAD_MOSFET]);
  EnergyState cmd;
  cmd.commandsValid = true;
  cmd.criticalLoadCommand = OutputCommand::On;
  cmd.secondaryLoadCommand = OutputCommand::Off;
  lc.apply(cmd);
  CHECK(cmd.loadOutputsApplied);
  CHECK_EQ(mock::pinLevel[Config::PIN_CRITICAL_LOAD_MOSFET], HIGH);
  CHECK_EQ(mock::pinLevel[Config::PIN_SECONDARY_LOAD_MOSFET], LOW);
  // No valid decision -> both OFF regardless of the stored commands.
  cmd.commandsValid = false;
  cmd.secondaryLoadCommand = OutputCommand::On;
  lc.apply(cmd);
  CHECK_EQ(mock::pinLevel[Config::PIN_CRITICAL_LOAD_MOSFET], LOW);
  CHECK_EQ(mock::pinLevel[Config::PIN_SECONDARY_LOAD_MOSFET], LOW);
  lc.forceAllOff(cmd);
  CHECK(cmd.criticalLoadCommand == OutputCommand::Off);
  // Mock and Disabled never touch a pin.
  freshMocks();
  LoadControl lm;
  lm.begin(ModuleMode::Mock);
  cmd.commandsValid = true; cmd.criticalLoadCommand = OutputCommand::On;
  lm.apply(cmd);
  CHECK(!cmd.loadOutputsApplied);
  CHECK_EQ(mock::digitalWrites, 0);
}

// ===========================================================================
// FW-13  Power source switching
// ===========================================================================
static void fw13_source_switching() {
  EnergyManager em;
  em.begin(ModuleMode::Mock);
  PowerState p;
  BatteryState b;
  EnergyState e;
  b.voltageValid = true; b.voltage_mV = 3700; b.level = BatteryLevel::Normal;
  p.solar.valid = true; p.load.valid = true; p.load.power_mW = 400;

  // Surplus 400 mW (< 500): stays on battery.
  p.solar.power_mW = 800;  em.update(p, b, e, 0);
  CHECK(e.sourceCommand == SourceSelect::Rest);
  // Surplus 600 mW: switches to solar (first switch has no lock-out).
  p.solar.power_mW = 1000; em.update(p, b, e, 500);
  CHECK(e.sourceCommand == SourceSelect::Switched);
  // Surplus drops to 50 mW (< 100) 1 s later: lock-out keeps solar.
  p.solar.power_mW = 450;  em.update(p, b, e, 1500);
  CHECK(e.sourceCommand == SourceSelect::Switched);
  // Between OFF and ON thresholds (300 mW): hysteresis keeps solar.
  p.solar.power_mW = 700;  em.update(p, b, e, 20000);
  CHECK(e.sourceCommand == SourceSelect::Switched);
  // Below 100 mW after the 10 s lock-out: back to battery.
  p.solar.power_mW = 450;  em.update(p, b, e, 20500);
  CHECK(e.sourceCommand == SourceSelect::Rest);
  // Big surplus again 5 s later: lock-out (10 s) delays the switch.
  p.solar.power_mW = 2000; em.update(p, b, e, 25500);
  CHECK(e.sourceCommand == SourceSelect::Rest);
  em.update(p, b, e, 30500);
  CHECK(e.sourceCommand == SourceSelect::Switched);
  // Solar sensor lost: immediate fallback to battery, lock-out ignored.
  p.solar.valid = false;   em.update(p, b, e, 31000);
  CHECK(e.sourceCommand == SourceSelect::Rest);

  // FIX (this work): battery unknown -> commands invalid AND the published
  // source is Rest (what SourceControl really applies).
  EnergyManager em2;
  em2.begin(ModuleMode::Mock);
  p.solar.valid = true; p.solar.power_mW = 3000;
  em2.update(p, b, e, 0);
  CHECK(e.sourceCommand == SourceSelect::Switched);
  BatteryState unknown;
  em2.update(p, unknown, e, 500);
  CHECK(!e.commandsValid);
  CHECK(e.sourceCommand == SourceSelect::Rest);
  CHECK(e.criticalLoadCommand == OutputCommand::Off);
  // Battery back: the lock-out restarted when the relay went to rest.
  em2.update(p, b, e, 1000);
  CHECK(e.sourceCommand == SourceSelect::Rest);
  em2.update(p, b, e, 10500);
  CHECK(e.sourceCommand == SourceSelect::Switched);

  // SourceControl pin: Hardware, active HIGH, rest = LOW, invalid -> rest.
  freshMocks();
  SourceControl sc;
  CHECK(sc.begin(ModuleMode::Hardware));
  CHECK_EQ(mock::pinLevel[Config::PIN_SOURCE_RELAY], LOW);
  CHECK(mock::pinIsOutput[Config::PIN_SOURCE_RELAY]);
  EnergyState cmd;
  cmd.commandsValid = true; cmd.sourceCommand = SourceSelect::Switched;
  sc.apply(cmd);
  CHECK_EQ(mock::pinLevel[Config::PIN_SOURCE_RELAY], HIGH);
  cmd.commandsValid = false;
  sc.apply(cmd);
  CHECK_EQ(mock::pinLevel[Config::PIN_SOURCE_RELAY], LOW);
  sc.forceRest(cmd);
  CHECK(cmd.sourceCommand == SourceSelect::Rest);
}

// ===========================================================================
// FW-14  Sensor failure handling
// ===========================================================================
static void fw14_sensor_failure() {
  // --- INA219 missing at start, appears later, disappears again ---
  freshMocks();
  mock::ina[0].present = false;
  mock::ina[1].present = true;
  PowerSensors ps;
  PowerState st;
  CHECK(ps.begin(ModuleMode::Hardware));        // module still runs
  CHECK(!ps.solarPresent());
  mock::ina219SetPhysical(1, 3700, 100);
  ps.update(st, 0);
  CHECK(!st.solar.valid);
  CHECK(st.load.valid);
  // Chip connected: re-probed, configured, then read.
  mock::ina[0].present = true;
  mock::ina219SetPhysical(0, 5000, 100);
  ps.update(st, 200);
  CHECK(st.solar.valid);
  CHECK_EQ(mock::ina[0].reg[5], Config::INA219_CALIBRATION);
  // Chip lost (cable): invalid, never a stale "valid" value.
  mock::ina[0].present = false;
  ps.update(st, 400);
  CHECK(!st.solar.valid);

  // --- Battery unknown -> loads OFF (safe state) ---
  BatteryMonitor bm;
  EnergyManager em;
  bm.begin(ModuleMode::Mock);
  em.begin(ModuleMode::Mock);
  BatteryState b;
  EnergyState e;
  mock::ina[1].present = false;
  ps.update(st, 600);
  bm.update(st, b, 600);
  em.update(st, b, e, 600);
  CHECK(!b.voltageValid);
  CHECK(!e.commandsValid);
  CHECK(e.criticalLoadCommand == OutputCommand::Off);
  CHECK(e.secondaryLoadCommand == OutputCommand::Off);

  // --- LDR stuck at 0 (broken LDR) while others are lit ---
  LightSensors ls;
  LightState l;
  ls.begin(ModuleMode::Mock);
  ls.setMockReading(0, 0);
  ls.setMockReading(1, 600); ls.setMockReading(2, 600); ls.setMockReading(3, 600);
  for (int i = 0; i < Config::LDR_FAULT_PERSIST_SAMPLES - 1; ++i) ls.update(l, 0);
  CHECK_EQ(l.faultMask, 0);                     // not yet: must persist 1 s
  ls.update(l, 0);
  CHECK_EQ(l.faultMask, 1);                     // channel 0 reported
  CHECK(l.valid);                               // raw values still sent
  // Tracker refuses to use it.
  Rig r;
  r.begin(ModuleMode::Mock);
  TrackingState ts;
  r.tracker.update(l, ts, 0);
  r.tracker.update(l, ts, 50);
  CHECK(!ts.errorValid);
  CHECK_EQ(ts.panCommand.angleDeg, 90);
  // Sensor repaired: one good sample clears the fault.
  ls.setMockReading(0, 600);
  ls.update(l, 0);
  CHECK_EQ(l.faultMask, 0);
  // A short shadow (0 for 5 samples) is NOT a fault.
  ls.setMockReading(2, 0);
  for (int i = 0; i < 5; ++i) ls.update(l, 0);
  CHECK_EQ(l.faultMask, 0);
  // All four dark at once is darkness, not a fault.
  for (int c = 0; c < 4; ++c) ls.setMockReading(static_cast<uint8_t>(c), 0);
  for (int i = 0; i < 40; ++i) ls.update(l, 0);
  CHECK_EQ(l.faultMask, 0);
  // looksStuck on its own.
  const uint16_t raw1[4] = {2, 500, 500, 500};
  const uint16_t raw2[4] = {2, 100, 100, 100};
  CHECK(LightSensors::looksStuck(raw1, 0));
  CHECK(!LightSensors::looksStuck(raw2, 0));    // neighbours not clearly lit
  CHECK(!LightSensors::looksStuck(raw1, 1));
  CHECK(!LightSensors::looksStuck(raw1, 9));    // bad channel index

  // --- OLED missing: module reports not initialised; FW keeps running ---
  freshMocks();
  Display dsp;
  CHECK(!dsp.begin(ModuleMode::Hardware));
  CHECK(!dsp.status().active());
  mock::oledPresent = true;
  Display ok;
  CHECK(ok.begin(ModuleMode::Hardware));
  SystemState s;
  ok.update(s, 0);
  CHECK(ok.lastWriteOk());
  CHECK(mock::oledBytes > 1000);                // init + 8 cleared lines + 1
  mock::oledPresent = false;                    // unplugged while running
  ok.update(s, 0);
  CHECK(!ok.lastWriteOk());
}

// ===========================================================================
// FW-15  UART telemetry messages
// ===========================================================================
static std::string stripCrlf(const std::string& s) {
  std::string r = s;
  while (!r.empty() && (r.back() == '\n' || r.back() == '\r')) r.pop_back();
  return r;
}

static void fw15_uart_messages() {
  freshMocks();
  Telemetry tm;
  CHECK(tm.begin(true));
  CHECK_EQ(Serial.baud(), 115200);
  const std::string boot = Serial.takeOutput();
  CHECK(boot.find("# HelioGrid started\r\n") == 0);
  CHECK(boot.find("#HG,uptime_ms,ldr0,") != std::string::npos);

  // Default state (nothing valid): every measurement is NA, never 0.
  SystemState s;
  s.status.uptimeMs = 4294967295UL;             // maximum uptime
  tm.sendStatus(s);
  std::string out = Serial.takeOutput();
  CHECK(out.size() >= 2 && out.substr(out.size() - 2) == "\r\n");  // CRLF end
  std::vector<std::string> f = splitCsv(stripCrlf(out));
  CHECK_EQ(f.size(), 24u);
  CHECK(f[0] == "HG");
  CHECK(f[1] == "4294967295");
  for (int i = 2; i <= 9; ++i) CHECK(f[i] == "NA");
  CHECK(f[10] == "0");
  for (int i = 11; i <= 17; ++i) CHECK(f[i] == "NA");
  CHECK(f[18] == "NA");
  CHECK(f[19] == "OFF" && f[20] == "OFF" && f[21] == "BATT");
  CHECK(f[22] == "0");

  // Fully valid state with extreme values: field order and units.
  s.status.uptimeMs = 12345;
  s.light.valid = true;
  s.light.raw[0] = 0; s.light.raw[1] = 1023; s.light.raw[2] = 5; s.light.raw[3] = 512;
  s.tracking.errorValid = true; s.tracking.panError = -100; s.tracking.tiltError = 100;
  s.tracking.panCommand = axis(10); s.tracking.tiltCommand = axis(170);
  s.tracking.actuatorsEnabled = true;
  s.power.solar = chan(32764, -3276, 131070);
  s.power.load = chan(3700, 100, 370);
  s.battery.voltageValid = true; s.battery.voltage_mV = 3700; s.battery.level = BatteryLevel::Full;
  s.energy.criticalLoadCommand = OutputCommand::On;
  s.energy.secondaryLoadCommand = OutputCommand::Off;
  s.energy.sourceCommand = SourceSelect::Switched;
  s.energy.commandsValid = true;
  s.status.hardwareAccessEnabled = true;
  tm.sendStatus(s);
  out = stripCrlf(Serial.takeOutput());
  CHECK(out == "HG,12345,0,1023,5,512,-100,100,10,170,1,32764,-3276,131070,"
               "3700,100,370,3700,FULL,ON,OFF,SOLAR,1,1");
  CHECK(out.size() < 256u);                     // PC line limit

  // Worst-case length (longest numbers everywhere) still far below 256.
  s.status.uptimeMs = 4294967295UL;
  s.light.raw[0] = s.light.raw[1] = s.light.raw[2] = s.light.raw[3] = 1023;
  s.power.load = chan(32764, -3276, 131070);
  s.battery.voltage_mV = 32764;
  tm.sendStatus(s);
  out = stripCrlf(Serial.takeOutput());
  CHECK(out.size() < 140u);
  printf("          worst-case telemetry line length: %u chars\n",
         static_cast<unsigned>(out.size()));

  // Battery level words.
  const BatteryLevel lv[] = {BatteryLevel::Critical, BatteryLevel::Low,
                             BatteryLevel::Normal, BatteryLevel::Unknown};
  const char* words[] = {"CRIT", "LOW", "NORM", "NA"};
  for (int i = 0; i < 4; ++i) {
    s.battery.level = lv[i];
    tm.sendStatus(s);
    CHECK(splitCsv(stripCrlf(Serial.takeOutput()))[18] == words[i]);
  }

  // Commands: CRLF and LF accepted, unknown -> ERR, long line -> ERR.
  s.status.faultFlags = FAULT_SOLAR_SENSOR | FAULT_LDR_STUCK;
  Serial.feedInput("PING\r\nHEADER\nFAULTS\nHELP\nbogus\n");
  tm.processIncoming(s);
  out = Serial.takeOutput();
  CHECK(out.find("PONG\r\n") == 0);
  CHECK(out.find("#HG,uptime_ms") != std::string::npos);
  CHECK(out.find("#FAULTS,3\r\n") != std::string::npos);
  CHECK(out.find("# commands: PING STATUS HEADER FAULTS HELP") != std::string::npos);
  CHECK(out.find("ERR unknown command") != std::string::npos);
  Serial.feedInput("THIS_COMMAND_IS_WAY_TOO_LONG_FOR_THE_BUFFER\nPING\n");
  tm.processIncoming(s);
  out = Serial.takeOutput();
  CHECK(out.find("ERR line too long") == 0);
  CHECK(out.find("PONG") != std::string::npos);   // recovers on next line
  // Partial command over two reads.
  Serial.feedInput("STA");
  tm.processIncoming(s);
  CHECK(Serial.takeOutput().empty());
  Serial.feedInput("TUS\n");
  tm.processIncoming(s);
  CHECK(Serial.takeOutput().find("HG,") == 0);
  // Empty lines ignored.
  Serial.feedInput("\n\r\n");
  tm.processIncoming(s);
  CHECK(Serial.takeOutput().empty());

  // Disabled telemetry prints nothing.
  Telemetry off;
  off.begin(false);
  off.sendStatus(s);
  off.sendHeader();
  CHECK(Serial.takeOutput().empty());
}

// ===========================================================================
// FW-16  Fast transitions between system states
// ===========================================================================
static void fw16_fast_transitions() {
  // Battery voltage wobbling +-30 mV around the Low threshold every update:
  // hysteresis limits the band changes.
  BatteryMonitor bm;
  bm.begin(ModuleMode::Mock);
  EnergyManager em;
  em.begin(ModuleMode::Mock);
  PowerState p;
  BatteryState b;
  EnergyState e;
  p.load.valid = true; p.solar.valid = true; p.solar.power_mW = 0; p.load.power_mW = 0;
  int levelChanges = 0, secToggles = 0;
  BatteryLevel last = BatteryLevel::Unknown;
  OutputCommand lastSec = OutputCommand::On;
  for (int i = 0; i < 200; ++i) {
    p.load.busVoltage_mV = (i % 2) ? 3430 : 3370;
    bm.update(p, b, static_cast<uint32_t>(i) * 1000u);
    em.update(p, b, e, static_cast<uint32_t>(i) * 1000u);
    if (b.level != last) { ++levelChanges; last = b.level; }
    if (i > 0 && e.secondaryLoadCommand != lastSec) ++secToggles;
    lastSec = e.secondaryLoadCommand;
  }
  CHECK(levelChanges <= 2);                     // Unknown -> Low, then stays
  CHECK(secToggles <= 1);

  // Solar surplus flipping between 50 and 900 mW every 500 ms for 60 s:
  // relay switches at most once per 10 s (contact protection).
  EnergyManager sm;
  sm.begin(ModuleMode::Mock);
  b.voltageValid = true; b.level = BatteryLevel::Normal; b.voltage_mV = 3700;
  p.load.power_mW = 100;
  int switches = 0;
  SourceSelect lastSrc = SourceSelect::Rest;
  for (uint32_t t = 0; t <= 60000; t += 500) {
    p.solar.power_mW = ((t / 500) % 2) ? 1000 : 150;
    sm.update(p, b, e, t);
    if (e.sourceCommand != lastSrc) { ++switches; lastSrc = e.sourceCommand; }
  }
  CHECK(switches <= 7);                         // 60 s / 10 s + first switch
  CHECK(switches >= 2);                         // but it does react

  // Light valid/invalid alternating every update: tracker never jumps.
  freshMocks();
  Rig r;
  r.begin(ModuleMode::Mock);
  TrackingState ts;
  LightState good = lightOf(100, 400, 100, 400);
  LightState bad = good; bad.valid = false;
  for (uint32_t t = 0; t < 5000; t += 50) {
    r.tracker.update(((t / 50) % 2) ? bad : good, ts, t);
  }
  // Every valid update follows an invalid one, so there is never a dt to
  // integrate over: the tracker stays put instead of jumping.
  CHECK_EQ(ts.panCommand.angleDeg, 90);

  // Sun jumping left/right every update: output bounded by the max step.
  Rig q;
  q.begin(ModuleMode::Mock);
  uint8_t prev = 90;
  int maxJump = 0;
  for (uint32_t t = 0; t < 5000; t += 50) {
    q.tracker.update(((t / 50) % 2) ? lightOf(0, 900, 0, 900) : lightOf(900, 0, 900, 0), ts, t);
    const int jump = abs(static_cast<int>(ts.panCommand.angleDeg) - static_cast<int>(prev));
    if (jump > maxJump) maxJump = jump;
    prev = ts.panCommand.angleDeg;
  }
  CHECK(maxJump <= 3);                          // 2 deg step + rounding
}

// ===========================================================================
int main() {
  printf("HelioGrid FIRMWARE unit tests (real firmware code on the PC, mocked hardware)\n\n");
  runCase("FW-01", "4 simulated LDR values (HW via analogRead A0-A3, Mock, Disabled)",
          "values in channel order, clamped to 0..1023, invalid when disabled", fw01_ldr_read);
  runCase("FW-02", "LDR sample sequences (fill, overflow, 1000 wraps, step, noise)",
          "moving average over 4 samples, rounded, no drift/overflow", fw02_moving_average);
  runCase("FW-03", "LDR quadrant patterns", "pan/tilt error % with correct sign and range", fw03_axis_errors);
  runCase("FW-04", "total light 199 / 200 / 0, invalid data",
          "dark below 200: errors invalid, position held", fw04_darkness);
  runCase("FW-05", "P, I, D, PID with known gains/dt; bad config",
          "output = textbook formula; unconfigured/dt=0 refused", fw05_pid);
  runCase("FW-06", "saturating error for 10 s, then reversal; extreme input",
          "output clamped to +-2; leaves saturation in < 2 s", fw06_antiwindup);
  runCase("FW-07", "errors 2/3 %; +-2 % noise for 10 s",
          "|e|<3 -> 0; servo command never changes", fw07_deadzone);
  runCase("FW-08", "angles 0/255; tracker pushed to both ends",
          "clamped to 10..170; max 2 deg per update", fw08_servo_limits);
  runCase("FW-09", "PeriodicTask at/just before interval; millis() wrap",
          "due exactly at interval, correct across 2^32 wrap", fw09_timing);
  runCase("FW-10", "fake INA219 registers (normal, max, negative, OVF); mock injection",
          "correct mV/mA/mW; OVF -> invalid; calibration written", fw10_ina219);
  runCase("FW-11", "battery voltages around every threshold, both directions",
          "bands Critical/Low/Normal/Full, +100 mV hysteresis rising", fw11_battery_states);
  runCase("FW-12", "battery discharge + recharge sequence; load pins",
          "secondary shed at Low, all at Critical; hysteresis; pins follow", fw12_load_shedding);
  runCase("FW-13", "solar surplus sequence; sensor loss; battery unknown",
          "switch >500/<100 mW, 10 s lock-out, fallback; Rest when undecided", fw13_source_switching);
  runCase("FW-14", "INA219 absent/appears/lost; LDR stuck; OLED missing",
          "invalid not stale; re-probe; loads OFF; fault after 1 s; no crash", fw14_sensor_failure);
  runCase("FW-15", "telemetry for empty/full/extreme state; commands",
          "24 fields, NA for missing, CRLF, matches header; command replies", fw15_uart_messages);
  runCase("FW-16", "fast oscillating battery, surplus, light validity, sun",
          "no chatter: hysteresis, relay lock-out, bounded steps", fw16_fast_transitions);
  return finishTests("Firmware unit tests");
}
