/**
 * @file    LoadControl.h
 * @brief   Drives the critical (planned D5) and secondary (planned D6) load
 *          MOSFETs according to EnergyState commands.
 *
 *  - HARDWARE: writes the pins (drive level from Config::MOSFET_ACTIVE_HIGH).
 *  - MOCK:     follows the commands without touching any pin.
 * If the EnergyManager has no valid decision, both loads are forced OFF.
 */
#ifndef HELIOGRID_LOAD_CONTROL_H
#define HELIOGRID_LOAD_CONTROL_H

#include <stdint.h>
#include "SystemState.h"

class LoadControl {
 public:
  LoadControl();

  /// In Hardware mode: sets both pins to OFF, then makes them outputs.
  bool begin(ModuleMode requested);

  /// Drives outputs to match energy.*LoadCommand (OFF if !commandsValid).
  /// Sets energy.loadOutputsApplied = true only when pins were written.
  void apply(EnergyState& energy);

  /// Forces both loads OFF.
  void forceAllOff(EnergyState& energy);

  const ModuleStatus& status() const;

 private:
  void writeOutput(uint8_t pin, OutputCommand command);

  ModuleStatus status_;
};

#endif  // HELIOGRID_LOAD_CONTROL_H
