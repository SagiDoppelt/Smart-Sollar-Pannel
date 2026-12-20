/**
 * @file    SourceControl.h
 * @brief   Drives the source switching relay (planned D7) according to
 *          EnergyState.sourceCommand.
 *
 *  - HARDWARE: writes the pin (drive level from Config::RELAY_ACTIVE_HIGH).
 *  - MOCK:     follows the command without touching any pin.
 * If the EnergyManager has no valid decision, the relay goes to Rest.
 * The minimum switching interval is enforced by EnergyManager.
 */
#ifndef HELIOGRID_SOURCE_CONTROL_H
#define HELIOGRID_SOURCE_CONTROL_H

#include <stdint.h>
#include "SystemState.h"

class SourceControl {
 public:
  SourceControl();

  /// In Hardware mode: sets the pin to "rest", then makes it an output.
  bool begin(ModuleMode requested);

  /// Drives the relay to match energy.sourceCommand (Rest if !commandsValid).
  void apply(EnergyState& energy);

  /// Returns the relay to its rest (de-energized) position.
  void forceRest(EnergyState& energy);

  const ModuleStatus& status() const;

 private:
  void writeRelay(SourceSelect select);

  ModuleStatus status_;
};

#endif  // HELIOGRID_SOURCE_CONTROL_H
