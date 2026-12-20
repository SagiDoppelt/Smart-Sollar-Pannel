/**
 * @file    SourceControl.cpp
 * @brief   SourceControl implementation.
 */
#include "SourceControl.h"

SourceControl::SourceControl() {}

bool SourceControl::begin(ModuleMode requested) {
  status_.mode = Config::resolveMode(requested);

  if (status_.mode == ModuleMode::Hardware) {
    writeRelay(SourceSelect::Rest);  // level first, then output
    pinMode(Config::PIN_SOURCE_RELAY, OUTPUT);
  }

  status_.initialized = (status_.mode != ModuleMode::Disabled);
  return status_.initialized;
}

void SourceControl::writeRelay(SourceSelect select) {
  const bool energize = (select == SourceSelect::Switched);
  digitalWrite(Config::PIN_SOURCE_RELAY,
               (energize == Config::RELAY_ACTIVE_HIGH) ? HIGH : LOW);
}

void SourceControl::apply(EnergyState& energy) {
  if (!status_.active()) {
    energy.sourceOutputApplied = false;
    return;
  }

  const SourceSelect select =
      energy.commandsValid ? energy.sourceCommand : SourceSelect::Rest;

  if (status_.mode == ModuleMode::Hardware) {
    writeRelay(select);
    energy.sourceOutputApplied = true;
  } else {
    energy.sourceOutputApplied = false;  // Mock: nothing was driven.
  }
}

void SourceControl::forceRest(EnergyState& energy) {
  energy.sourceCommand = SourceSelect::Rest;
  if (status_.mode == ModuleMode::Hardware && status_.initialized) {
    writeRelay(SourceSelect::Rest);
    energy.sourceOutputApplied = true;
  } else {
    energy.sourceOutputApplied = false;
  }
}

const ModuleStatus& SourceControl::status() const { return status_; }
