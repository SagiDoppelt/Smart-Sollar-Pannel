/**
 * @file    EnergyManager.h
 * @brief   Energy management decision layer.
 *
 * Decides load and source commands (EnergyState) from measurements.
 * Pure logic: it never touches pins; LoadControl and SourceControl apply
 * its decisions.
 *
 * Load rules (by battery voltage band):
 *   Critical -> both loads OFF
 *   Low      -> critical ON, secondary OFF
 *   Normal/Full -> both loads ON
 *   Unknown  -> no valid decision (loads stay OFF)
 * Source rule (relay):
 *   Switch to solar when solar power exceeds load power by
 *   SOLAR_SURPLUS_ON_MW; back to battery below SOLAR_SURPLUS_OFF_MW.
 *   At most one switch per SOURCE_MIN_SWITCH_MS, except falling back to
 *   battery when solar data is missing.
 */
#ifndef HELIOGRID_ENERGY_MANAGER_H
#define HELIOGRID_ENERGY_MANAGER_H

#include <stdint.h>
#include "SystemState.h"

class EnergyManager {
 public:
  EnergyManager();

  bool begin(ModuleMode requested);

  void update(const PowerState& power, const BatteryState& battery,
              EnergyState& out, uint32_t nowMs);

  const ModuleStatus& status() const;

 private:
  SourceSelect decideSource(const PowerState& power, uint32_t nowMs);

  ModuleStatus status_;
  SourceSelect source_;
  uint32_t     lastSwitchMs_;
  bool         hasSwitched_;
};

#endif  // HELIOGRID_ENERGY_MANAGER_H
