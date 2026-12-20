/**
 * @file    fw_sim.cpp
 * @brief   HelioGrid system simulator with the REAL firmware in the loop.
 *
 * This program #includes the unchanged HelioGrid.ino, so the firmware's own
 * setup(), loop(), scheduler, modules, Config.h values and Telemetry code
 * run here exactly as on the Uno (default configuration: sensors in Mock
 * mode, actuators Disabled, HARDWARE_ACCESS_ENABLED = false).
 *
 * Around the firmware sits a simple, explicit PLANT MODEL (sun, LDR head,
 * servos, solar panel, battery, loads). Each millisecond it:
 *   1. computes what the 4 LDRs and the 2 INA219 sensors would measure,
 *   2. injects it with the firmware's mock hooks
 *      (LightSensors::setMockReading, PowerSensors::setMockReading),
 *   3. calls the firmware's loop(),
 *   4. moves the simulated servos toward the angles the firmware commanded
 *      and applies the load / relay commands to the battery model,
 *   5. passes the firmware's serial output through a TRANSPORT FAULT layer
 *      (drop, corrupt, split) and writes it to <scenario>_telemetry.txt.
 * The PC software reads that file with "heliogrid.exe --replay".
 *
 * Every scenario is deterministic (fixed random seed) and ends with checks
 * on the simulated physics (PASS/FAIL). Outputs per scenario, in --out:
 *   <name>_telemetry.txt  exact bytes the PC would receive
 *   <name>_truth.csv      plant truth every 100 ms (for graphs)
 *   <name>_expected.txt   what the PC must find in the telemetry file
 *
 * MODEL LIMITS: the plant is a simplified software model chosen to exercise
 * the code. It is NOT a validated model of the real tracker, LDR head,
 * panel or battery; no hardware performance can be concluded from it.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <new>
#include <string>
#include <vector>

#include "Arduino.h"
#include "Wire.h"

// The real firmware sketch (setup, loop, all module instances, gState).
#include "../../HelioGrid/HelioGrid.ino"

static_assert(!Config::HARDWARE_ACCESS_ENABLED,
              "the system simulator must run the production configuration");

// ===========================================================================
// Plant model parameters  [SIMULATION ASSUMPTIONS, not measured]
// ===========================================================================
namespace plant {
constexpr double LDR_FULL_SCALE   = 800.0;  // ADC counts at full sun, aligned
constexpr double LDR_AMBIENT      = 4.0;    // ADC counts in darkness
constexpr double LDR_GAIN         = 0.8;    // max relative brightening per side
constexpr double LDR_SPAN_DEG     = 30.0;   // misalignment giving full contrast
constexpr double SERVO_SLEW_DPS   = 300.0;  // servo speed, deg/s (loaded MG90S guess)
constexpr double PANEL_PMAX_MW    = 1500.0; // panel power at full sun, aligned
constexpr double PANEL_VOC_MV     = 6000.0;
constexpr double CHARGE_EFF       = 0.90;
constexpr double BASE_LOAD_MW     = 60.0;   // always-on part of the load side
constexpr double CRIT_LOAD_MW     = 250.0;
constexpr double SEC_LOAD_MW      = 400.0;
constexpr double BAT_CAPACITY_MWH = 40.0;   // TOY capacity: thresholds within minutes
constexpr double BAT_R_MOHM       = 150.0;  // internal resistance
// With this head model the firmware error is 0.5*LDR_GAIN*100/LDR_SPAN_DEG
// = 1.33 % per degree, so the firmware dead band (3 %) equals 2.25 deg of
// pointing error, and integer degree commands add up to 0.5 deg. A tracker
// that works as designed therefore rests anywhere within ~2.75 deg of the
// sun; "aligned" below means within 3.5 deg.
constexpr double ALIGN_TOL_DEG    = 3.5;
}  // namespace plant

// ===========================================================================
// Simulation state
// ===========================================================================
struct Scenario;

struct Sim {
  // time
  uint64_t simMs = 0;           // since scenario start (never resets)
  uint32_t deviceMs = 0;        // Arduino millis() (resets on restart)
  // sun and panel (servo-angle coordinates, degrees)
  double sunPan = 90, sunTilt = 90, sun = 1.0;
  double panelPan = 90, panelTilt = 90;   // actual (simulated) servo angles
  double shadeLdr[4] = {1, 1, 1, 1};      // per-LDR shading factor
  double noiseCounts = 0;                 // LDR noise standard deviation
  int    stuckLdr = -1;                   // LDR forced to 0 (broken)
  bool   solarSensorDead = false;
  // battery
  double soc = 0.6;
  double batV = 3.7;
  double solarMw = 0, loadMw = 0;
  double solarEnergyMwh = 0;              // truth, integrated every ms
  // transport faults
  bool   dropOutput = false;              // communication interruption
  int    corruptEveryN = 0;               // corrupt every N-th telemetry line
  int    telemetryCount = 0;              // telemetry lines produced
  // bookkeeping
  uint32_t rng = 12345;
  FILE*  telemetry = nullptr;
  FILE*  truth = nullptr;
  std::string pending;                    // partial serial line
  // expected counts for the PC
  int linesTelemetryDelivered = 0;
  int linesCorrupted = 0;
  int linesDropped = 0;
  int restarts = 0;
  int headersDelivered = 0;
  // observations for checks
  std::vector<std::string> deliveredTelemetry;
};

static Sim S;

static double urand() {  // deterministic 0..1
  S.rng = S.rng * 1664525u + 1013904223u;
  return (S.rng >> 8) / 16777216.0;
}
static double gauss() {  // Box-Muller
  double u1 = urand(), u2 = urand();
  if (u1 < 1e-12) u1 = 1e-12;
  return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}
static double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ===========================================================================
// Firmware reset (power-on): re-construct every static object of the .ino
// ===========================================================================
static void firmwareColdStart() {
  gState = SystemState();
  new (&lightSensors) LightSensors();
  new (&panServo) ServoMotor(Config::PIN_SERVO_PAN, Config::SERVO_PAN_MIN_DEG, Config::SERVO_PAN_MAX_DEG);
  new (&tiltServo) ServoMotor(Config::PIN_SERVO_TILT, Config::SERVO_TILT_MIN_DEG, Config::SERVO_TILT_MAX_DEG);
  new (&panPid) PIDController();
  new (&tiltPid) PIDController();
  new (&tracker) DualAxisTracker(panServo, tiltServo, panPid, tiltPid);
  new (&powerSensors) PowerSensors();
  new (&batteryMonitor) BatteryMonitor();
  new (&loadControl) LoadControl();
  new (&sourceControl) SourceControl();
  new (&energyManager) EnergyManager();
  new (&display) Display();
  new (&telemetry) Telemetry();
  mock::resetPins();
  mock::wireReset();
  S.deviceMs = 0;
  mock::setMillis(0);
  setup();
}

// ===========================================================================
// Plant -> sensors
// ===========================================================================
static void injectSensors() {
  // LDR head: misalignment brightens one side and darkens the other.
  const double ePan  = S.sunPan - S.panelPan;
  const double eTilt = S.sunTilt - S.panelTilt;
  const double sPan  = clampd(ePan / plant::LDR_SPAN_DEG, -1, 1);
  const double sTilt = clampd(eTilt / plant::LDR_SPAN_DEG, -1, 1);
  // channel order: 0 top-left, 1 top-right, 2 bottom-left, 3 bottom-right
  const int right[4] = {-1, 1, -1, 1};
  const int top[4]   = {1, 1, -1, -1};
  for (int i = 0; i < 4; ++i) {
    double v = plant::LDR_FULL_SCALE * S.sun * S.shadeLdr[i] *
               (1.0 + 0.5 * plant::LDR_GAIN * (right[i] * sPan + top[i] * sTilt));
    v += plant::LDR_AMBIENT + S.noiseCounts * gauss();
    if (i == S.stuckLdr) v = 0;
    lightSensors.setMockReading(static_cast<uint8_t>(i),
                                static_cast<uint16_t>(clampd(floor(v + 0.5), 0, 1023)));
  }

  // Solar panel: power falls with the cosine of the pointing error.
  const double cosP = cos(ePan * M_PI / 180.0) * cos(eTilt * M_PI / 180.0);
  S.solarMw = plant::PANEL_PMAX_MW * S.sun * clampd(cosP, 0, 1);
  const double vSolar = (S.sun > 0.05) ? plant::PANEL_VOC_MV : plant::PANEL_VOC_MV * S.sun / 0.05;
  const double iSolar = (vSolar > 1.0) ? S.solarMw / vSolar * 1000.0 : 0.0;
  powerSensors.setMockReading(true, static_cast<int32_t>(vSolar), static_cast<int32_t>(iSolar),
                              !S.solarSensorDead);

  // Load INA219 sits between battery and converter: battery V, load current.
  const double iLoad = S.loadMw / S.batV;  // mA (mW / V)
  powerSensors.setMockReading(false, static_cast<int32_t>(S.batV * 1000.0),
                              static_cast<int32_t>(iLoad), true);
}

// ===========================================================================
// Firmware commands -> plant
// ===========================================================================
static void applyActuators(double dtS) {
  // Servos: move toward the COMMANDED angle at a limited speed. In the
  // default configuration the servos are Disabled, so the firmware only
  // computes commands; the simulator plays the role of the servos.
  if (gState.tracking.panCommand.valid) {
    const double step = plant::SERVO_SLEW_DPS * dtS;
    S.panelPan += clampd(gState.tracking.panCommand.angleDeg - S.panelPan, -step, step);
  }
  if (gState.tracking.tiltCommand.valid) {
    const double step = plant::SERVO_SLEW_DPS * dtS;
    S.panelTilt += clampd(gState.tracking.tiltCommand.angleDeg - S.panelTilt, -step, step);
  }

  // Loads: what the energy manager commanded (safe state if not valid).
  const bool valid = gState.energy.commandsValid;
  const bool crit = valid && gState.energy.criticalLoadCommand == OutputCommand::On;
  const bool sec  = valid && gState.energy.secondaryLoadCommand == OutputCommand::On;
  S.loadMw = plant::BASE_LOAD_MW + (crit ? plant::CRIT_LOAD_MW : 0) + (sec ? plant::SEC_LOAD_MW : 0);

  // Battery (TOY model): net power = charged solar - load.
  const double netMw = S.solarMw * plant::CHARGE_EFF - S.loadMw;
  S.soc = clampd(S.soc + netMw * dtS / 3600.0 / plant::BAT_CAPACITY_MWH, 0, 1);
  const double ocv = 3.0 + 1.2 * S.soc;                      // 3.0 .. 4.2 V
  const double iA = (S.loadMw - S.solarMw * plant::CHARGE_EFF) / 1000.0 / ocv;
  S.batV = ocv - iA * plant::BAT_R_MOHM / 1000.0;
  S.solarEnergyMwh += S.solarMw * dtS / 3600.0;
}

// ===========================================================================
// Firmware serial output -> transport fault layer -> file
// ===========================================================================
static void deliverLine(const std::string& lineWithEol) {
  const bool isTelemetry = lineWithEol.compare(0, 3, "HG,") == 0;
  if (S.dropOutput) {
    if (isTelemetry) ++S.linesDropped;
    return;  // cable "unplugged": bytes lost
  }
  std::string out = lineWithEol;
  if (isTelemetry) {
    const int n = ++S.telemetryCount;
    if (S.corruptEveryN > 0 && n % S.corruptEveryN == 0) {
      // Alternate between three realistic faults.
      switch ((n / S.corruptEveryN) % 3) {
        case 0: out = out.substr(0, out.size() / 2) + "\r\n"; break;  // truncated
        case 1: out[out.size() / 3] = '#'; break;                       // noise byte
        default: out.insert(out.size() / 2, ",99"); break;              // extra field
      }
      ++S.linesCorrupted;
    } else {
      ++S.linesTelemetryDelivered;
      std::string clean = out;
      while (!clean.empty() && (clean.back() == '\n' || clean.back() == '\r')) clean.pop_back();
      S.deliveredTelemetry.push_back(clean);
    }
  } else if (lineWithEol.compare(0, 4, "#HG,") == 0) {
    ++S.headersDelivered;
  }
  fwrite(out.data(), 1, out.size(), S.telemetry);
}

static void pumpSerial() {
  S.pending += Serial.takeOutput();
  size_t pos;
  while ((pos = S.pending.find('\n')) != std::string::npos) {
    deliverLine(S.pending.substr(0, pos + 1));
    S.pending.erase(0, pos + 1);
  }
}

// ===========================================================================
// Scenario framework
// ===========================================================================
typedef void (*ScenarioStep)(double tS);  // called every ms before loop()

struct Check {
  std::string what;
  bool ok;
};
static std::vector<Check> gChecks;
static void check(bool ok, const std::string& what) { gChecks.push_back({what, ok}); }

// Per-scenario observation helpers (filled while running)
struct Obs {
  int    samples = 0;            // after warm-up
  int    alignedSamples = 0;     // |pointing error| <= 2 deg on both axes
  double maxPointErr = 0;
  double sumSolar = 0;
  int    cmdChangesPan = 0;
  uint8_t lastCmdPan = 0;
  bool   seenCritBothOn = false;
  bool   seenLowSecOn = false;
  int    sourceChanges = 0;
  SourceSelect lastSource = SourceSelect::Rest;
  uint64_t lastSourceChangeMs = 0;
  uint64_t minSourceGapMs = UINT64_MAX;
  bool   levelSeen[5] = {};
  bool   errInvalidSeen = false;
  uint16_t faultsSeen = 0;
  double holdPanAtDarkStart = -1;
  bool   moveDuringDark = false;
  int    secShedEvents = 0;
  OutputCommand lastSec = OutputCommand::Off;
};
static Obs O;

static void observe(uint64_t warmupMs) {
  const TrackingState& tr = gState.tracking;
  const EnergyState& en = gState.energy;
  if (tr.panCommand.angleDeg != O.lastCmdPan) { ++O.cmdChangesPan; O.lastCmdPan = tr.panCommand.angleDeg; }
  if (en.commandsValid && gState.battery.level == BatteryLevel::Critical &&
      (en.criticalLoadCommand == OutputCommand::On || en.secondaryLoadCommand == OutputCommand::On))
    O.seenCritBothOn = true;
  if (en.commandsValid && gState.battery.level == BatteryLevel::Low &&
      en.secondaryLoadCommand == OutputCommand::On)
    O.seenLowSecOn = true;
  if (en.sourceCommand != O.lastSource) {
    if (O.sourceChanges > 0) {
      const uint64_t gap = S.simMs - O.lastSourceChangeMs;
      if (gap < O.minSourceGapMs) O.minSourceGapMs = gap;
    }
    ++O.sourceChanges;
    O.lastSource = en.sourceCommand;
    O.lastSourceChangeMs = S.simMs;
  }
  if (O.lastSec == OutputCommand::On && en.secondaryLoadCommand == OutputCommand::Off) ++O.secShedEvents;
  O.lastSec = en.secondaryLoadCommand;
  O.levelSeen[static_cast<int>(gState.battery.level)] = true;
  if (!tr.errorValid) O.errInvalidSeen = true;
  O.faultsSeen = static_cast<uint16_t>(O.faultsSeen | gState.status.faultFlags);
  if (S.simMs >= warmupMs && S.simMs % 100 == 0) {
    const double e = fmax(fabs(S.sunPan - S.panelPan), fabs(S.sunTilt - S.panelTilt));
    ++O.samples;
    if (e <= plant::ALIGN_TOL_DEG) ++O.alignedSamples;
    if (e > O.maxPointErr) O.maxPointErr = e;
    O.sumSolar += S.solarMw;
  }
}

static void writeTruth() {
  if (S.simMs % 100 != 0) return;
  fprintf(S.truth,
          "%.1f,%u,%.2f,%.2f,%.2f,%.2f,%d,%d,%.3f,%.1f,%.1f,%.4f,%.3f,%s,%s,%s,%s,%d,%d,%u\n",
          S.simMs / 1000.0, S.deviceMs, S.sunPan, S.sunTilt, S.panelPan, S.panelTilt,
          gState.tracking.panCommand.angleDeg, gState.tracking.tiltCommand.angleDeg, S.sun,
          S.solarMw, S.loadMw, S.soc, S.batV,
          gState.energy.criticalLoadCommand == OutputCommand::On ? "ON" : "OFF",
          gState.energy.secondaryLoadCommand == OutputCommand::On ? "ON" : "OFF",
          gState.energy.sourceCommand == SourceSelect::Switched ? "SOLAR" : "BATT",
          gState.battery.level == BatteryLevel::Critical ? "CRIT"
          : gState.battery.level == BatteryLevel::Low    ? "LOW"
          : gState.battery.level == BatteryLevel::Normal ? "NORM"
          : gState.battery.level == BatteryLevel::Full   ? "FULL" : "NA",
          gState.tracking.errorValid ? gState.tracking.panError : 9999,
          gState.tracking.errorValid ? gState.tracking.tiltError : 9999,
          gState.status.faultFlags);
}

struct Scenario {
  const char* name;
  const char* description;
  double durationS;
  void (*init)();
  ScenarioStep step;
  void (*evaluate)();
  uint64_t warmupMs;
};

// ===========================================================================
// Scenarios
// ===========================================================================
// 1. High sun, slow sun motion (normal day)
static void sc_high_init() { S.sun = 1.0; S.sunPan = 100; S.sunTilt = 70; }
static void sc_high_step(double t) { S.sunPan = 100 + 0.05 * t; }
static void sc_high_eval() {
  check(O.alignedSamples >= O.samples * 95 / 100, "pointing error <= 3.5 deg (dead band) in >= 95% of samples after warm-up");
  check(O.sumSolar / O.samples >= 0.97 * plant::PANEL_PMAX_MW, "mean solar power >= 97% of aligned maximum");
}

// 2. Low sun intensity (30 %)
static void sc_low_init() { S.sun = 0.3; S.sunPan = 60; S.sunTilt = 110; }
static void sc_low_step(double) {}
static void sc_low_eval() {
  check(O.alignedSamples >= O.samples * 95 / 100, "still tracks at 30% sun (within 3.5 deg >= 95%)");
  check(gState.tracking.errorValid, "not classified as dark");
}

// 3. Horizontal light-source move: 40 deg step at t = 10 s
static void sc_h_init() { S.sun = 1.0; S.sunPan = 70; S.sunTilt = 90; }
static void sc_h_step(double t) { S.sunPan = (t < 10.0) ? 70 : 110; }
static double gSettleS = -1;
static void sc_h_eval() {
  check(gSettleS >= 0 && gSettleS < 6.0, "pan settles within 3.5 deg in < 6 s after a 40 deg step");
  check(fabs(S.panelTilt - 90) <= 1.0, "tilt stays put during a pure pan move");
}

// 4. Vertical move
static void sc_v_init() { S.sun = 1.0; S.sunPan = 90; S.sunTilt = 60; }
static void sc_v_step(double t) { S.sunTilt = (t < 10.0) ? 60 : 100; }
static void sc_v_eval() {
  check(gSettleS >= 0 && gSettleS < 6.0, "tilt settles within 3.5 deg in < 6 s after a 40 deg step");
  check(fabs(S.panelPan - 90) <= 1.0, "pan stays put during a pure tilt move");
}

// 5. Both axes: circular sun path, 4 deg/s
static void sc_both_init() { S.sun = 1.0; S.sunPan = 90; S.sunTilt = 90; }
static void sc_both_step(double t) {
  S.sunPan = 90 + 30 * sin(t * 0.13);
  S.sunTilt = 90 + 30 * cos(t * 0.13) - 30;
}
static void sc_both_eval() {
  check(O.maxPointErr < 8.0, "max pointing error < 8 deg while the sun moves ~4 deg/s on both axes");
  check(O.alignedSamples >= O.samples * 70 / 100, "aligned (<= 3.5 deg) >= 70% of the time");
}

// 6. LDR noise (sigma 15 counts) with a fixed sun
static void sc_noise_init() { S.sun = 0.6; S.sunPan = 95; S.sunTilt = 85; S.noiseCounts = 15; }
static void sc_noise_step(double) {}
static void sc_noise_eval() {
  check(O.cmdChangesPan < 40, "servo command changes < 40 times in 60 s (dead band + filter stop jitter)");
  check(O.maxPointErr < 4.0, "pointing error stays < 4 deg with noise");
}

// 7. Sudden shading: cloud (uniform) then a shadow on one LDR pair
static void sc_shade_init() { S.sun = 1.0; S.sunPan = 90; S.sunTilt = 90; }
static void sc_shade_step(double t) {
  S.sun = (t >= 20 && t < 30) ? 0.12 : 1.0;                 // passing cloud
  const bool side = (t >= 40 && t < 45);                    // object shades the right side
  S.shadeLdr[1] = S.shadeLdr[3] = side ? 0.3 : 1.0;
}
static double gPanAt45 = 0;
static void sc_shade_eval() {
  check(fabs(gPanAt45 - 90) > 3.0, "one-sided shadow does deflect the tracker (expected behaviour)");
  check(fabs(S.panelPan - 90) <= plant::ALIGN_TOL_DEG, "tracker returns to the sun after the shadow");
}

// 8. Transition to darkness and back
static void sc_dark_init() { S.sun = 1.0; S.sunPan = 120; S.sunTilt = 80; }
static void sc_dark_step(double t) {
  S.sun = (t < 15) ? 1.0 : (t < 45 ? 0.01 : 1.0);
  if (t >= 15 && t < 45) S.sunPan = 120 - (t - 15);  // sun "moves" while dark
  if (t >= 45) S.sunPan = 90;
  if (t > 16 && t < 45) {
    if (O.holdPanAtDarkStart < 0) O.holdPanAtDarkStart = gState.tracking.panCommand.angleDeg;
    else if (gState.tracking.panCommand.angleDeg != O.holdPanAtDarkStart) O.moveDuringDark = true;
  }
}
static void sc_dark_eval() {
  check(O.errInvalidSeen, "tracking error reported invalid (NA) in the dark");
  check(!O.moveDuringDark, "servo commands frozen while dark");
  check(fabs(S.panelPan - 90) <= plant::ALIGN_TOL_DEG, "re-acquires the sun after darkness");
}

// 9. Battery charge / discharge cycle (sun on, off, on)
static void sc_cycle_init() { S.sun = 1.0; S.soc = 0.55; S.sunPan = 90; S.sunTilt = 90; }
static void sc_cycle_step(double t) { S.sun = (t < 100) ? 1.0 : (t < 260 ? 0.0 : 1.0); }
static void sc_cycle_eval() {
  check(O.levelSeen[static_cast<int>(BatteryLevel::Full)], "battery reaches FULL while charging");
  check(O.levelSeen[static_cast<int>(BatteryLevel::Low)], "battery reaches LOW while discharging");
  check(!O.seenCritBothOn && !O.seenLowSecOn, "loads always match the battery band");
}

// 10. Low battery, no sun: shedding order
static void sc_lowbat_init() { S.sun = 0.0; S.soc = 0.40; }
static void sc_lowbat_step(double) {}
static void sc_lowbat_eval() {
  check(O.levelSeen[static_cast<int>(BatteryLevel::Low)], "LOW band reached");
  check(O.levelSeen[static_cast<int>(BatteryLevel::Critical)], "CRITICAL band reached");
  check(!O.seenLowSecOn, "secondary load never ON in LOW");
  check(!O.seenCritBothOn, "no load ON in CRITICAL");
  check(S.loadMw <= plant::BASE_LOAD_MW + 1, "all switchable loads shed at the end");
}

// 11. Power source switching with fluctuating sun
static void sc_source_init() { S.sun = 0.2; S.soc = 0.7; S.sunPan = 90; S.sunTilt = 90; }
static void sc_source_step(double t) {
  // square wave: 3 s bright / 3 s dim -> tries to switch every 3 s
  S.sun = (static_cast<int>(t / 3.0) % 2) ? 1.0 : 0.15;
}
static void sc_source_eval() {
  check(O.sourceChanges >= 3, "relay switched several times");
  check(O.minSourceGapMs >= Config::SOURCE_MIN_SWITCH_MS,
        "never two relay changes closer than SOURCE_MIN_SWITCH_MS (10 s)");
}

// 12. Load connect / disconnect around the LOW threshold (hysteresis)
static void sc_loads_init() { S.sun = 0.0; S.soc = 0.36; }
static void sc_loads_step(double t) { S.sun = (static_cast<int>(t / 20.0) % 2) ? 0.35 : 0.0; }
static void sc_loads_eval() {
  check(O.secShedEvents >= 1, "secondary load disconnected at least once");
  check(O.secShedEvents <= 6, "no rapid on/off chatter of the secondary load");
  check(!O.seenLowSecOn, "secondary never ON while LOW");
}

// 13. Sensor failures: solar INA219 dead 20..40 s, LDR0 broken 50..65 s
static void sc_fail_init() { S.sun = 1.0; S.sunPan = 90; S.sunTilt = 90; }
static void sc_fail_step(double t) {
  S.solarSensorDead = (t >= 20 && t < 40);
  S.stuckLdr = (t >= 50 && t < 65) ? 0 : -1;
  if (t >= 30 && t < 30.001) Serial.feedInput("FAULTS\n");   // PC asks while failed
}
static void sc_fail_eval() {
  check((O.faultsSeen & FAULT_SOLAR_SENSOR) != 0, "FAULT_SOLAR_SENSOR raised");
  check((O.faultsSeen & FAULT_LDR_STUCK) != 0, "FAULT_LDR_STUCK raised");
  check(gState.status.faultFlags == 0, "all faults cleared after repair");
  check(O.errInvalidSeen, "tracking error NA while LDR broken");
}

// 14. Communication interruption 30..38 s
static void sc_comm_init() { S.sun = 1.0; }
static void sc_comm_step(double t) { S.dropOutput = (t >= 30 && t < 38); }
static void sc_comm_eval() {
  check(S.linesDropped >= 7 && S.linesDropped <= 9, "about 8 telemetry lines lost");
}

// 15. Corrupted and partial telemetry + one firmware restart at 40 s
static bool gRestartDone = false;
static void sc_bad_init() { S.sun = 1.0; S.corruptEveryN = 7; gRestartDone = false; }
static void sc_bad_step(double t) {
  if (!gRestartDone && t >= 40) {
    gRestartDone = true;
    ++S.restarts;
    firmwareColdStart();          // uptime back to 0, boot text + header
  }
}
static void sc_bad_eval() {
  check(S.linesCorrupted >= 10, "corrupted lines were injected");
  check(S.headersDelivered == 2, "header delivered at boot and after the restart");
}

static Scenario kScenarios[] = {
    {"high_sun", "full sun, slow sun motion", 120, sc_high_init, sc_high_step, sc_high_eval, 10000},
    {"low_sun", "30% sun intensity", 60, sc_low_init, sc_low_step, sc_low_eval, 10000},
    {"move_horizontal", "40 deg horizontal step of the light source", 30, sc_h_init, sc_h_step, sc_h_eval, 0},
    {"move_vertical", "40 deg vertical step of the light source", 30, sc_v_init, sc_v_step, sc_v_eval, 0},
    {"move_both", "light moving on both axes (~4 deg/s)", 90, sc_both_init, sc_both_step, sc_both_eval, 15000},
    {"ldr_noise", "LDR noise sigma 15 counts", 60, sc_noise_init, sc_noise_step, sc_noise_eval, 10000},
    {"sudden_shade", "cloud (uniform) then one-sided shadow", 60, sc_shade_init, sc_shade_step, sc_shade_eval, 0},
    {"darkness", "day -> night -> day", 60, sc_dark_init, sc_dark_step, sc_dark_eval, 0},
    {"battery_cycle", "battery charge then discharge then charge", 320, sc_cycle_init, sc_cycle_step, sc_cycle_eval, 0},
    {"low_battery", "no sun, battery runs down", 200, sc_lowbat_init, sc_lowbat_step, sc_lowbat_eval, 0},
    {"source_switching", "sun fluctuating every 3 s", 90, sc_source_init, sc_source_step, sc_source_eval, 0},
    {"load_switching", "battery around LOW threshold, sun on/off", 200, sc_loads_init, sc_loads_step, sc_loads_eval, 0},
    {"sensor_failure", "solar INA219 dead, then LDR0 broken", 80, sc_fail_init, sc_fail_step, sc_fail_eval, 0},
    {"comm_loss", "8 s communication interruption", 60, sc_comm_init, sc_comm_step, sc_comm_eval, 0},
    {"bad_telemetry", "every 7th line corrupted + firmware restart", 80, sc_bad_init, sc_bad_step, sc_bad_eval, 0},
};

// ===========================================================================
// Runner
// ===========================================================================
static bool runScenario(const Scenario& sc, const std::string& outDir) {
  S = Sim();
  O = Obs();
  gChecks.clear();
  gSettleS = -1;
  gPanAt45 = 0;
  Serial.clear();

  const std::string base = outDir + "/" + sc.name;
  S.telemetry = fopen((base + "_telemetry.txt").c_str(), "wb");
  S.truth = fopen((base + "_truth.csv").c_str(), "w");
  if (!S.telemetry || !S.truth) {
    printf("cannot write to %s\n", outDir.c_str());
    return false;
  }
  fprintf(S.truth, "# SIMULATION ONLY - plant model, not hardware data\n"
                   "t_s,device_ms,sun_pan_deg,sun_tilt_deg,panel_pan_deg,panel_tilt_deg,"
                   "pan_cmd_deg,tilt_cmd_deg,sun_rel,solar_mW,load_mW,soc,bat_V,"
                   "crit_load,sec_load,source,bat_level,pan_err_pct,tilt_err_pct,fault_flags\n");

  sc.init();
  firmwareColdStart();
  pumpSerial();

  const uint64_t endMs = static_cast<uint64_t>(sc.durationS * 1000.0);
  bool settled = false;
  double settleRef = 0;
  for (S.simMs = 0; S.simMs <= endMs; ++S.simMs) {
    const double t = S.simMs / 1000.0;
    sc.step(t);
    injectSensors();
    mock::setMillis(S.deviceMs);
    loop();
    applyActuators(0.001);
    pumpSerial();
    observe(sc.warmupMs);
    writeTruth();
    // settling time after the step at t = 10 s (scenarios 3 and 4)
    if (S.simMs >= 10000 && (sc.step == sc_h_step || sc.step == sc_v_step)) {
      const double e = fmax(fabs(S.sunPan - S.panelPan), fabs(S.sunTilt - S.panelTilt));
      if (e <= plant::ALIGN_TOL_DEG) {
        if (!settled) { settled = true; settleRef = t; }
      } else {
        settled = false;
      }
      if (settled && t - settleRef >= 3.0 && gSettleS < 0) gSettleS = settleRef - 10.0;
    }
    if (sc.step == sc_shade_step && S.simMs == 45000) gPanAt45 = S.panelPan;
    ++S.deviceMs;
  }
  // A partial line that never got its newline stays undelivered (like a
  // cable pulled mid-line): write it to the file too, the PC must ignore it.
  if (!S.pending.empty() && !S.dropOutput) fwrite(S.pending.data(), 1, S.pending.size(), S.telemetry);
  fclose(S.telemetry);
  fclose(S.truth);

  sc.evaluate();

  FILE* ex = fopen((base + "_expected.txt").c_str(), "w");
  if (ex) {
    fprintf(ex, "telemetry_lines %d\ncorrupted_lines %d\ndropped_lines %d\nrestarts %d\n"
                "headers %d\nsolar_energy_mWh %.6f\nduration_s %.3f\n",
            S.linesTelemetryDelivered, S.linesCorrupted, S.linesDropped, S.restarts,
            S.headersDelivered, S.solarEnergyMwh, sc.durationS);
    fclose(ex);
  }

  bool all = true;
  for (const Check& c : gChecks) all = all && c.ok;
  printf("  SIM %-17s %s | %s (%.0f s simulated)\n", sc.name, all ? "PASS" : "FAIL",
         sc.description, sc.durationS);
  for (const Check& c : gChecks) printf("        [%s] %s\n", c.ok ? "ok" : "FAIL", c.what.c_str());
  if (sc.step == sc_h_step || sc.step == sc_v_step)
    printf("        measured settling time: %.2f s\n", gSettleS);
  printf("        telemetry lines delivered %d, corrupted %d, dropped %d, restarts %d\n",
         S.linesTelemetryDelivered, S.linesCorrupted, S.linesDropped, S.restarts);
  return all;
}

int main(int argc, char** argv) {
  std::string outDir = "results/sim";
  std::string only;
  for (int i = 1; i < argc; ++i) {
    if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) outDir = argv[++i];
    else if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) only = argv[++i];
    else if (strcmp(argv[i], "--list") == 0) {
      for (const Scenario& sc : kScenarios) printf("%-18s %s\n", sc.name, sc.description);
      return 0;
    } else {
      printf("usage: fw_sim [--out DIR] [--scenario NAME] [--list]\n");
      return 2;
    }
  }
  printf("HelioGrid system simulator - REAL firmware (setup/loop) + plant model\n");
  printf("SIMULATION ONLY: results say nothing about the real hardware.\n\n");
  int failed = 0, run = 0;
  for (const Scenario& sc : kScenarios) {
    if (!only.empty() && only != sc.name) continue;
    ++run;
    if (!runScenario(sc, outDir)) ++failed;
  }
  printf("\nSimulator scenarios: %d run, %d failed\n", run, failed);
  return (run > 0 && failed == 0) ? 0 : 1;
}
