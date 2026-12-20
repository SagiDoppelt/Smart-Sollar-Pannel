/**
 * @file    BatteryMonitor.cpp
 * @brief   BatteryMonitor implementation (voltage bands with hysteresis).
 */
#include "BatteryMonitor.h"

BatteryMonitor::BatteryMonitor() {}

bool BatteryMonitor::begin(ModuleMode requested) {
  status_.mode = Config::resolveMode(requested);
  status_.initialized = (status_.mode != ModuleMode::Disabled);
  return status_.initialized;
}

BatteryLevel BatteryMonitor::bandOf(int32_t mv) {
  if (mv < Config::BATTERY_CRITICAL_MV) return BatteryLevel::Critical;
  if (mv < Config::BATTERY_LOW_MV)      return BatteryLevel::Low;
  if (mv >= Config::BATTERY_FULL_MV)    return BatteryLevel::Full;
  return BatteryLevel::Normal;
}

BatteryLevel BatteryMonitor::classify(int32_t mv, BatteryLevel previous) {
  const BatteryLevel now = bandOf(mv);
  if (previous == BatteryLevel::Unknown) {
    return now;
  }
  if (now < previous) {
    return now;  // Getting worse: react immediately.
  }
  // Getting better: only if still better after subtracting the hysteresis.
  const BatteryLevel withMargin = bandOf(mv - Config::BATTERY_HYSTERESIS_MV);
  return (withMargin > previous) ? withMargin : previous;
}

void BatteryMonitor::update(const PowerState& power, BatteryState& out,
                            uint32_t nowMs) {
  if (!status_.active()) {
    return;
  }
  if (!power.load.valid) {
    // No measurement: say so. Keep nothing that looks like a real value.
    out.voltageValid = false;
    out.level        = BatteryLevel::Unknown;
    return;
  }
  out.voltage_mV   = power.load.busVoltage_mV;
  out.voltageValid = true;
  out.level        = classify(out.voltage_mV, out.level);
  out.timestampMs  = nowMs;
}

const ModuleStatus& BatteryMonitor::status() const { return status_; }
