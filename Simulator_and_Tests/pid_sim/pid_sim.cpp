/**
 * @file    pid_sim.cpp
 * @brief   PID study of the tracking loop - SIMULATION ONLY.
 *
 * Uses the REAL firmware classes: LightSensors (moving average),
 * DualAxisTracker (error %, dead band, angle clamp, max step),
 * PIDController (gains, limits, anti-windup), ServoMotor and PeriodicTask
 * with the firmware's 50 ms periods. Only the gains are changed between
 * runs, through the public PIDController::setGains().
 *
 * PLANT MODEL (explicit, simplified, NOT validated):
 *   - one axis (pan); tilt is kept aligned
 *   - LDR head: error % = 40 % * clamp(misalignment / 30 deg, -1, 1)
 *     -> 1.33 %/deg, so the 3 % dead band = 2.25 deg
 *   - LDR counts = 800 * (1 +- 0.4 * s) + ambient + gaussian noise
 *   - servo: first-order lag (tau 80 ms) plus speed limit 300 deg/s
 *
 * IMPORTANT: gains that look good here are NOT a calibration of the real
 * tracker. The real LDR head geometry, servo dynamics, mechanical play and
 * light conditions decide the real behaviour; tune on the hardware.
 *
 * Output (results/pid): one CSV time series per run + pid_summary.csv.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include "Arduino.h"

#include "Config.h"
#include "DualAxisTracker.h"
#include "LightSensors.h"
#include "PIDController.h"
#include "Scheduler.h"
#include "ServoMotor.h"
#include "SystemState.h"

namespace model {
constexpr double FULL = 800.0, AMBIENT = 4.0, HALF_GAIN = 0.4, SPAN_DEG = 30.0;
constexpr double TAU_S = 0.080, SLEW_DPS = 300.0;
constexpr double DEADBAND_DEG = 3.0 / (HALF_GAIN * 100.0 / SPAN_DEG);  // 2.25
}  // namespace model

struct Gains { const char* name; const char* family; float kp, ki, kd; };

struct RunResult {
  std::string name, family, test;
  double kp, ki, kd;
  double riseS = -1, settleS = -1, overshootPct = 0, steadyErrDeg = 0;
  double rmsErrDeg = 0, cmdChangesPerMin = 0, recoveryS = -1;
  int    minCmd = 999, maxCmd = -1;
};

static uint32_t rngState = 1;
static double gaussNoise() {
  rngState = rngState * 1664525u + 1013904223u; double u1 = ((rngState >> 8) + 1) / 16777217.0;
  rngState = rngState * 1664525u + 1013904223u; double u2 = (rngState >> 8) / 16777216.0;
  return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

typedef double (*SunFn)(double t);

/// Runs one closed-loop simulation. Writes a CSV if path != nullptr.
static RunResult simulate(const Gains& g, const char* test, SunFn sun, double durationS,
                          double noiseCounts, double stepTimeS, double stepFrom, double stepTo,
                          const char* csvPath) {
  ServoMotor pan(Config::PIN_SERVO_PAN, Config::SERVO_PAN_MIN_DEG, Config::SERVO_PAN_MAX_DEG);
  ServoMotor tilt(Config::PIN_SERVO_TILT, Config::SERVO_TILT_MIN_DEG, Config::SERVO_TILT_MAX_DEG);
  PIDController panPid, tiltPid;
  DualAxisTracker tracker(pan, tilt, panPid, tiltPid);
  LightSensors ldr;
  pan.begin(ModuleMode::Mock);
  tilt.begin(ModuleMode::Mock);
  ldr.begin(ModuleMode::Mock);
  tracker.begin(ModuleMode::Mock);
  panPid.setGains(g.kp, g.ki, g.kd);     // the only thing changed per run
  PeriodicTask lightTask(Config::INTERVAL_LIGHT_MS), trackTask(Config::INTERVAL_TRACKING_MS);
  lightTask.start(0);
  trackTask.start(0);
  rngState = 777;

  LightState light;
  TrackingState ts;
  double panel = Config::SERVO_HOME_DEG, lagged = panel;
  RunResult r;
  r.name = g.name; r.family = g.family; r.test = test; r.kp = g.kp; r.ki = g.ki; r.kd = g.kd;

  FILE* f = csvPath ? fopen(csvPath, "w") : nullptr;
  if (f) fprintf(f, "# SIMULATION ONLY (plant model), gains %s Kp=%g Ki=%g Kd=%g\n"
                    "t_s,sun_deg,panel_deg,cmd_deg,pan_err_pct,error_deg\n", g.name, g.kp, g.ki, g.kd);

  const double amp = stepTo - stepFrom;
  double peak = stepFrom, sumSq = 0, sumSteady = 0;
  int nSq = 0, nSteady = 0, changes = 0;
  int lastCmd = Config::SERVO_HOME_DEG;
  bool t10 = false;
  double t10s = 0, lastOutside = stepTimeS;
  for (uint32_t ms = 0; ms <= static_cast<uint32_t>(durationS * 1000); ++ms) {
    const double t = ms / 1000.0;
    const double s = sun(t);
    const double e = s - panel;
    const double sp = fmax(-1.0, fmin(1.0, e / model::SPAN_DEG));
    const double right = model::FULL * (1 + model::HALF_GAIN * sp), left = model::FULL * (1 - model::HALF_GAIN * sp);
    const double v[4] = {left, right, left, right};  // TL TR BL BR (tilt aligned)
    for (int i = 0; i < 4; ++i) {
      double c = v[i] + model::AMBIENT + noiseCounts * gaussNoise();
      c = fmax(0.0, fmin(1023.0, floor(c + 0.5)));
      ldr.setMockReading(static_cast<uint8_t>(i), static_cast<uint16_t>(c));
    }
    if (lightTask.isDue(ms)) ldr.update(light, ms);
    if (trackTask.isDue(ms)) tracker.update(light, ts, ms);

    // servo: speed-limited first-order lag toward the command
    const double cmd = ts.panCommand.valid ? ts.panCommand.angleDeg : panel;
    double d = (cmd - lagged) * (0.001 / model::TAU_S);
    const double maxStep = model::SLEW_DPS * 0.001;
    d = fmax(-maxStep, fmin(maxStep, d));
    lagged += d;
    panel = lagged;

    const int c = static_cast<int>(cmd);
    if (c != lastCmd) { if (t > stepTimeS + 5.0) ++changes; lastCmd = c; }
    if (c < r.minCmd) r.minCmd = c;
    if (c > r.maxCmd) r.maxCmd = c;

    if (t >= stepTimeS) {
      // rise time 10 % -> 90 % of the step
      const double prog = (amp != 0) ? (panel - stepFrom) / amp : 0;
      if (!t10 && prog >= 0.1) { t10 = true; t10s = t; }
      if (t10 && r.riseS < 0 && prog >= 0.9) r.riseS = t - t10s;
      if (amp > 0 ? panel > peak : panel < peak) peak = panel;
      if (fabs(s - panel) > model::DEADBAND_DEG + 0.5) lastOutside = t;
      sumSq += e * e; ++nSq;
      if (t >= durationS - 5.0) { sumSteady += fabs(e); ++nSteady; }
    }
    if (f && ms % 20 == 0)
      fprintf(f, "%.3f,%.3f,%.3f,%d,%d,%.3f\n", t, s, panel, c,
              ts.errorValid ? ts.panError : 9999, e);
  }
  if (f) fclose(f);
  r.settleS = (lastOutside < durationS - 1.0) ? lastOutside - stepTimeS : -1;
  r.overshootPct = (amp != 0) ? fmax(0.0, (peak - stepTo) / amp * 100.0) : 0;
  r.steadyErrDeg = nSteady ? sumSteady / nSteady : 0;
  r.rmsErrDeg = nSq ? sqrt(sumSq / nSq) : 0;
  const double steadyMin = (durationS - stepTimeS - 5.0) / 60.0;
  r.cmdChangesPerMin = steadyMin > 0 ? changes / steadyMin : 0;
  return r;
}

// ---- sun trajectories ----
static double sunStep(double t) { return t < 1.0 ? 90.0 : 120.0; }
static double sunFixed(double) { return 100.0; }  // tracker starts at 90
static double sunBeyondLimit(double t) { return t < 1.0 ? 90.0 : (t < 21.0 ? 190.0 : 120.0); }
static double sunSweep(double t) { return 90.0 + 100.0 * sin(t * 0.2); }  // -10..190

int main(int argc, char** argv) {
  std::string out = (argc > 1) ? argv[1] : "results/pid";
  printf("HelioGrid PID simulation - SIMULATION ONLY, not a hardware calibration\n");
  printf("model: 1.33 %%/deg, dead band = %.2f deg, servo tau %.0f ms, %.0f deg/s\n\n",
         model::DEADBAND_DEG, model::TAU_S * 1000, model::SLEW_DPS);

  const Gains gains[] = {
      {"P_kp0.02", "P", 0.02f, 0.0f, 0.0f},
      {"P_kp0.05_default", "P", 0.05f, 0.0f, 0.0f},
      {"P_kp0.10", "P", 0.10f, 0.0f, 0.0f},
      {"P_kp0.30", "P", 0.30f, 0.0f, 0.0f},
      {"PI_kp0.05_ki0.02", "PI", 0.05f, 0.02f, 0.0f},
      {"PI_kp0.05_ki0.20", "PI", 0.05f, 0.20f, 0.0f},
      {"PID_kp0.05_ki0.02_kd0.002", "PID", 0.05f, 0.02f, 0.002f},
      {"PID_kp0.05_ki0.02_kd0.010", "PID", 0.05f, 0.02f, 0.010f},
  };
  std::vector<RunResult> all;

  // A. 30 deg step response for every gain set
  for (const Gains& g : gains) {
    const std::string p = out + "/step_" + g.name + ".csv";
    all.push_back(simulate(g, "step30", sunStep, 20.0, 0.0, 1.0, 90.0, 120.0, p.c_str()));
  }
  // B. noise sensitivity (fixed sun at 100 deg, start aligned at 90 -> small step)
  const double noise[] = {0.0, 10.0, 25.0};
  for (double n : noise) {
    for (int k : {1, 3, 5}) {
      char tname[32];
      snprintf(tname, sizeof(tname), "noise%.0f", n);
      const std::string p = out + "/noise" + std::to_string(static_cast<int>(n)) + "_" + gains[k].name + ".csv";
      RunResult r = simulate(gains[k], tname, sunFixed, 60.0, n, 1.0, 90.0, 100.0, p.c_str());
      r.riseS = r.settleS = -1; r.overshootPct = 0;  // only RMS / chatter matter here
      all.push_back(r);
    }
  }
  // C. anti-windup: sun beyond the 170 deg limit for 20 s, then back to 120
  for (int k : {1, 4, 5}) {
    const std::string p = out + "/windup_" + std::string(gains[k].name) + ".csv";
    RunResult r = simulate(gains[k], "windup", sunBeyondLimit, 40.0, 0.0, 21.0, 170.0, 120.0, p.c_str());
    // recovery = time after t=21 s until the panel is within dead band of 120
    FILE* f = fopen(p.c_str(), "r");
    char line[256];
    double rec = -1;
    if (f) {
      while (fgets(line, sizeof(line), f)) {
        double t, s, pn; int c, e; double ed;
        if (sscanf(line, "%lf,%lf,%lf,%d,%d,%lf", &t, &s, &pn, &c, &e, &ed) == 6 &&
            t >= 21.0 && fabs(120.0 - pn) <= model::DEADBAND_DEG + 0.5) { rec = t - 21.0; break; }
      }
      fclose(f);
    }
    r.recoveryS = rec;
    all.push_back(r);
  }
  // D. angle limits: sun sweeping -10..190 deg
  {
    const std::string p = out + "/limits_sweep.csv";
    RunResult r = simulate(gains[1], "limits", sunSweep, 60.0, 0.0, 0.0, 90.0, 90.0, p.c_str());
    r.riseS = r.settleS = -1; r.overshootPct = 0;   // only min/max command matter here
    all.push_back(r);
  }

  // ---- summary ----
  const std::string sp = out + "/pid_summary.csv";
  FILE* s = fopen(sp.c_str(), "w");
  if (s) fprintf(s, "# SIMULATION ONLY - not measured on hardware\n"
                    "test,name,family,kp,ki,kd,rise_s,settle_s,overshoot_pct,steady_err_deg,"
                    "rms_err_deg,cmd_changes_per_min,recovery_s,min_cmd_deg,max_cmd_deg\n");
  printf("%-8s %-28s %6s %6s %6s %8s %9s %8s %8s %7s %7s\n", "test", "gains", "rise", "settle",
         "OS%", "ss_err", "rms_err", "chg/min", "recov", "minCmd", "maxCmd");
  int fails = 0;
  for (const RunResult& r : all) {
    printf("%-8s %-28s %6.2f %6.2f %6.1f %8.2f %9.2f %8.1f %8.2f %7d %7d\n", r.test.c_str(),
           r.name.c_str(), r.riseS, r.settleS, r.overshootPct, r.steadyErrDeg, r.rmsErrDeg,
           r.cmdChangesPerMin, r.recoveryS, r.minCmd, r.maxCmd);
    if (s) fprintf(s, "%s,%s,%s,%g,%g,%g,%.3f,%.3f,%.2f,%.3f,%.3f,%.2f,%.3f,%d,%d\n", r.test.c_str(),
                   r.name.c_str(), r.family.c_str(), r.kp, r.ki, r.kd, r.riseS, r.settleS,
                   r.overshootPct, r.steadyErrDeg, r.rmsErrDeg, r.cmdChangesPerMin, r.recoveryS,
                   r.minCmd, r.maxCmd);
    // Hard checks that must hold for ANY gain set (firmware properties):
    if (r.minCmd < Config::SERVO_PAN_MIN_DEG || r.maxCmd > Config::SERVO_PAN_MAX_DEG) {
      printf("  FAIL: command outside servo limits\n");
      ++fails;
    }
  }
  if (s) fclose(s);
  // Property checks on the default gains
  const RunResult& def = all[1];
  const bool defOk = def.settleS > 0 && def.settleS < 5.0 && def.steadyErrDeg <= model::DEADBAND_DEG + 0.5;
  printf("\nCHECK default gains settle < 5 s with steady error <= dead band: %s\n", defOk ? "PASS" : "FAIL");
  if (!defOk) ++fails;
  printf("CHECK commands stay within %d..%d deg in every run: %s\n", Config::SERVO_PAN_MIN_DEG,
         Config::SERVO_PAN_MAX_DEG, fails == 0 ? "PASS" : "FAIL");
  printf("Results: %s (+ one CSV per run)\n", sp.c_str());
  return fails == 0 ? 0 : 1;
}
