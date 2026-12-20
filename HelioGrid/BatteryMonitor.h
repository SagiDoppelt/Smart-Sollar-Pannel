/**
 * @file    BatteryMonitor.h
 * @brief   Monitoring of the 18650 battery storage.
 *
 * Takes the battery voltage from the load INA219 bus voltage (see
 * Config.h) and classifies it into a voltage band (Critical/Low/Normal/Full)
 * with hysteresis. It does NOT estimate State of Charge.
 * Pure logic: Mock and Hardware behave the same; the data source decides.
 */
#ifndef HELIOGRID_BATTERY_MONITOR_H
#define HELIOGRID_BATTERY_MONITOR_H

#include <stdint.h>
#include "SystemState.h"

class BatteryMonitor {
 public:
  BatteryMonitor();

  bool begin(ModuleMode requested);

  void update(const PowerState& power, BatteryState& out, uint32_t nowMs);

  const ModuleStatus& status() const;

  /// Pure calculation, public so it can be tested on its own.
  /// Drops a level immediately; rises only after +hysteresis.
  static BatteryLevel classify(int32_t voltage_mV, BatteryLevel previous);

 private:
  static BatteryLevel bandOf(int32_t voltage_mV);

  ModuleStatus status_;
};

#endif  // HELIOGRID_BATTERY_MONITOR_H
