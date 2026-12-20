/**
 * @file    LoadControl.cpp
 * @brief   LoadControl implementation.
 */
#include "LoadControl.h"

namespace {
uint8_t levelFor(OutputCommand command) {
  const bool on = (command == OutputCommand::On);
  // Active-high: ON = HIGH. Active-low: ON = LOW.
  return (on == Config::MOSFET_ACTIVE_HIGH) ? HIGH : LOW;
}
}  // namespace

LoadControl::LoadControl() {}

bool LoadControl::begin(ModuleMode requested) {
  status_.mode = Config::resolveMode(requested);

  if (status_.mode == ModuleMode::Hardware) {
    // Set the OFF level BEFORE switching to output, so the load never
    // blinks on during start-up.
    writeOutput(Config::PIN_CRITICAL_LOAD_MOSFET, OutputCommand::Off);
    writeOutput(Config::PIN_SECONDARY_LOAD_MOSFET, OutputCommand::Off);
    pinMode(Config::PIN_CRITICAL_LOAD_MOSFET, OUTPUT);
    pinMode(Config::PIN_SECONDARY_LOAD_MOSFET, OUTPUT);
  }

  status_.initialized = (status_.mode != ModuleMode::Disabled);
  return status_.initialized;
}

void LoadControl::writeOutput(uint8_t pin, OutputCommand command) {
  digitalWrite(pin, levelFor(command));
}

void LoadControl::apply(EnergyState& energy) {
  if (!status_.active()) {
    energy.loadOutputsApplied = false;
    return;
  }

  // No valid decision -> safe state.
  const OutputCommand critical =
      energy.commandsValid ? energy.criticalLoadCommand : OutputCommand::Off;
  const OutputCommand secondary =
      energy.commandsValid ? energy.secondaryLoadCommand : OutputCommand::Off;

  if (status_.mode == ModuleMode::Hardware) {
    writeOutput(Config::PIN_CRITICAL_LOAD_MOSFET, critical);
    writeOutput(Config::PIN_SECONDARY_LOAD_MOSFET, secondary);
    energy.loadOutputsApplied = true;
  } else {
    energy.loadOutputsApplied = false;  // Mock: nothing was driven.
  }
}

void LoadControl::forceAllOff(EnergyState& energy) {
  energy.criticalLoadCommand  = OutputCommand::Off;
  energy.secondaryLoadCommand = OutputCommand::Off;
  if (status_.mode == ModuleMode::Hardware && status_.initialized) {
    writeOutput(Config::PIN_CRITICAL_LOAD_MOSFET, OutputCommand::Off);
    writeOutput(Config::PIN_SECONDARY_LOAD_MOSFET, OutputCommand::Off);
    energy.loadOutputsApplied = true;
  } else {
    energy.loadOutputsApplied = false;
  }
}

const ModuleStatus& LoadControl::status() const { return status_; }
