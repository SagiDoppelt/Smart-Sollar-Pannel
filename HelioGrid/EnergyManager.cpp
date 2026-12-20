/**
 * @file    EnergyManager.cpp
 * @brief   EnergyManager implementation.
 */
#include "EnergyManager.h"

EnergyManager::EnergyManager()
    : source_(SourceSelect::Rest), lastSwitchMs_(0), hasSwitched_(false) {}

bool EnergyManager::begin(ModuleMode requested) {
  status_.mode = Config::resolveMode(requested);
  source_      = SourceSelect::Rest;
  hasSwitched_ = false;
  status_.initialized = (status_.mode != ModuleMode::Disabled);
  return status_.initialized;
}

SourceSelect EnergyManager::decideSource(const PowerState& power,
                                         uint32_t nowMs) {
  if (!power.solar.valid || !power.load.valid) {
    // Unknown solar situation: battery (relay at rest) is the safe choice.
    if (source_ != SourceSelect::Rest) {
      source_       = SourceSelect::Rest;
      lastSwitchMs_ = nowMs;
      hasSwitched_  = true;
    }
    return source_;
  }

  const int32_t surplus_mW = power.solar.power_mW - power.load.power_mW;

  SourceSelect wanted = source_;
  if (source_ == SourceSelect::Rest && surplus_mW > Config::SOLAR_SURPLUS_ON_MW) {
    wanted = SourceSelect::Switched;
  } else if (source_ == SourceSelect::Switched &&
             surplus_mW < Config::SOLAR_SURPLUS_OFF_MW) {
    wanted = SourceSelect::Rest;
  }

  const bool waitedLongEnough =
      !hasSwitched_ ||
      static_cast<uint32_t>(nowMs - lastSwitchMs_) >= Config::SOURCE_MIN_SWITCH_MS;

  if (wanted != source_ && waitedLongEnough) {
    source_       = wanted;
    lastSwitchMs_ = nowMs;
    hasSwitched_  = true;
  }
  return source_;
}

void EnergyManager::update(const PowerState& power,
                           const BatteryState& battery, EnergyState& out,
                           uint32_t nowMs) {
  if (!status_.active()) {
    return;
  }

  out.timestampMs = nowMs;

  if (!battery.voltageValid || battery.level == BatteryLevel::Unknown) {
    // Without a battery measurement no decision is made. LoadControl and
    // SourceControl then apply the safe state (loads OFF, relay at rest),
    // so the published commands say exactly that: telemetry and display
    // must never show "SOLAR" while the relay is really at rest.
    out.criticalLoadCommand  = OutputCommand::Off;
    out.secondaryLoadCommand = OutputCommand::Off;
    if (source_ != SourceSelect::Rest) {
      source_       = SourceSelect::Rest;  // the relay really went to rest
      lastSwitchMs_ = nowMs;               // restart the relay lock-out
      hasSwitched_  = true;
    }
    out.sourceCommand = SourceSelect::Rest;
    out.commandsValid = false;
    return;
  }

  switch (battery.level) {
    case BatteryLevel::Critical:
      out.criticalLoadCommand  = OutputCommand::Off;
      out.secondaryLoadCommand = OutputCommand::Off;
      break;
    case BatteryLevel::Low:
      out.criticalLoadCommand  = OutputCommand::On;
      out.secondaryLoadCommand = OutputCommand::Off;
      break;
    case BatteryLevel::Normal:
    case BatteryLevel::Full:
    default:
      out.criticalLoadCommand  = OutputCommand::On;
      out.secondaryLoadCommand = OutputCommand::On;
      break;
  }

  out.sourceCommand = decideSource(power, nowMs);
  out.commandsValid = true;
}

const ModuleStatus& EnergyManager::status() const { return status_; }
