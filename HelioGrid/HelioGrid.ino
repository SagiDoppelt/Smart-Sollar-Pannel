/**
 * @file    HelioGrid.ino
 * @brief   HelioGrid: smart solar tracking and energy management.
 *          Main sketch: owns the shared state, the module instances and
 *          the cooperative scheduler.
 *
 * Target : Arduino Uno R3 (ATmega328P, 2 KB SRAM, 32 KB Flash)
 *
 * Default configuration (see Config.h) runs on a bare Uno: sensors are
 * simulated, the logic runs, data is printed over USB at 115200 baud, and
 * no actuator is driven (Config::HARDWARE_ACCESS_ENABLED = false).
 */

#include "Config.h"
#include "SystemState.h"
#include "Scheduler.h"
#include "LightSensors.h"
#include "ServoMotor.h"
#include "PIDController.h"
#include "DualAxisTracker.h"
#include "PowerSensors.h"
#include "BatteryMonitor.h"
#include "LoadControl.h"
#include "SourceControl.h"
#include "EnergyManager.h"
#include "Display.h"
#include "Telemetry.h"

// ---------------------------------------------------------------------------
// Single shared system state
// ---------------------------------------------------------------------------
static SystemState gState;

// ---------------------------------------------------------------------------
// Module instances (static storage, no dynamic allocation)
// ---------------------------------------------------------------------------
static LightSensors    lightSensors;
static ServoMotor      panServo(Config::PIN_SERVO_PAN, Config::SERVO_PAN_MIN_DEG,
                                Config::SERVO_PAN_MAX_DEG);
static ServoMotor      tiltServo(Config::PIN_SERVO_TILT, Config::SERVO_TILT_MIN_DEG,
                                 Config::SERVO_TILT_MAX_DEG);
static PIDController   panPid;
static PIDController   tiltPid;
static DualAxisTracker tracker(panServo, tiltServo, panPid, tiltPid);
static PowerSensors    powerSensors;
static BatteryMonitor  batteryMonitor;
static LoadControl     loadControl;
static SourceControl   sourceControl;
static EnergyManager   energyManager;
static Display         display;
static Telemetry       telemetry;

// ---------------------------------------------------------------------------
// Periodic tasks (rollover-safe millis() timing)
// ---------------------------------------------------------------------------
static PeriodicTask lightTask(Config::INTERVAL_LIGHT_MS);
static PeriodicTask trackingTask(Config::INTERVAL_TRACKING_MS);
static PeriodicTask powerTask(Config::INTERVAL_POWER_MS);
static PeriodicTask batteryTask(Config::INTERVAL_BATTERY_MS);
static PeriodicTask energyTask(Config::INTERVAL_ENERGY_MS);
static PeriodicTask displayTask(Config::INTERVAL_DISPLAY_MS);
static PeriodicTask telemetryTask(Config::INTERVAL_TELEMETRY_MS);

// ---------------------------------------------------------------------------
// Fault flags: rebuilt from the current module data every loop, so a flag
// clears by itself when the problem goes away.
// ---------------------------------------------------------------------------
static uint16_t computeFaultFlags() {
  uint16_t f = 0;
  if (gState.light.faultMask != 0) f |= FAULT_LDR_STUCK;
  if (powerSensors.status().active()) {
    if (!gState.power.solar.valid) f |= FAULT_SOLAR_SENSOR;
    if (!gState.power.load.valid)  f |= FAULT_LOAD_SENSOR;
  }
  if (batteryMonitor.status().active() && !gState.battery.voltageValid) {
    f |= FAULT_BATTERY_UNKNOWN;
  }
  if (display.status().active() && !display.lastWriteOk()) f |= FAULT_DISPLAY;
  return f;
}

void setup() {
  gState.status.hardwareAccessEnabled = Config::HARDWARE_ACCESS_ENABLED;

  // Telemetry first, so start-up messages can be printed.
  telemetry.begin(Config::TELEMETRY_ENABLED);

  // Outputs first: put loads and relay in their safe state as early as
  // possible (only touches pins in Hardware mode).
  loadControl.begin(Config::MODE_LOAD_CONTROL);
  sourceControl.begin(Config::MODE_SOURCE_CONTROL);
  loadControl.forceAllOff(gState.energy);
  sourceControl.forceRest(gState.energy);

  lightSensors.begin(Config::MODE_LIGHT_SENSORS);
  panServo.begin(Config::MODE_SERVOS);
  tiltServo.begin(Config::MODE_SERVOS);
  tracker.begin(Config::MODE_TRACKER);  // sets PIDs, homes and attaches servos
  powerSensors.begin(Config::MODE_POWER_SENSORS);
  batteryMonitor.begin(Config::MODE_BATTERY);
  energyManager.begin(Config::MODE_ENERGY_MANAGER);
  display.begin(Config::MODE_DISPLAY);

  // Publish module availability into the shared state.
  gState.status.lightSensors  = lightSensors.status();
  gState.status.panServo      = panServo.status();
  gState.status.tiltServo     = tiltServo.status();
  gState.status.tracker       = tracker.status();
  gState.status.powerSensors  = powerSensors.status();
  gState.status.battery       = batteryMonitor.status();
  gState.status.loadControl   = loadControl.status();
  gState.status.sourceControl = sourceControl.status();
  gState.status.energyManager = energyManager.status();
  gState.status.display       = display.status();
  gState.status.telemetry     = telemetry.status();

  const uint32_t now = millis();
  lightTask.start(now);
  trackingTask.start(now);
  powerTask.start(now);
  batteryTask.start(now);
  energyTask.start(now);
  displayTask.start(now);
  telemetryTask.start(now);
}

void loop() {
  // Non-blocking cooperative loop: no delay(), each task runs when due.
  const uint32_t now = millis();
  gState.status.uptimeMs = now;

  if (lightTask.isDue(now) && lightSensors.status().active()) {
    lightSensors.update(gState.light, now);
  }

  if (trackingTask.isDue(now) && tracker.status().active()) {
    tracker.update(gState.light, gState.tracking, now);
  }

  if (powerTask.isDue(now) && powerSensors.status().active()) {
    powerSensors.update(gState.power, now);
  }

  if (batteryTask.isDue(now) && batteryMonitor.status().active()) {
    batteryMonitor.update(gState.power, gState.battery, now);
  }

  if (energyTask.isDue(now)) {
    if (energyManager.status().active()) {
      energyManager.update(gState.power, gState.battery, gState.energy, now);
    }
    // Both apply() calls fall back to the safe state (loads OFF, relay at
    // rest) whenever gState.energy.commandsValid is false.
    loadControl.apply(gState.energy);
    sourceControl.apply(gState.energy);
  }

  gState.status.faultFlags = computeFaultFlags();

  if (displayTask.isDue(now) && display.status().active()) {
    display.update(gState, now);
  }

  if (telemetry.status().active()) {
    telemetry.processIncoming(gState);
    if (telemetryTask.isDue(now)) {
      telemetry.sendStatus(gState);
    }
  }

  // TODO(tune): Watchdog (avr/wdt.h) once worst-case loop time is measured.
}
