/**
 * @file    Telemetry.cpp
 * @brief   Telemetry implementation (CSV out, line commands in).
 *          All fixed text uses F() so it stays in Flash, not SRAM.
 */
#include "Telemetry.h"
#include <string.h>

namespace {
void printLevel(BatteryLevel level) {
  switch (level) {
    case BatteryLevel::Critical: Serial.print(F("CRIT")); break;
    case BatteryLevel::Low:      Serial.print(F("LOW"));  break;
    case BatteryLevel::Normal:   Serial.print(F("NORM")); break;
    case BatteryLevel::Full:     Serial.print(F("FULL")); break;
    case BatteryLevel::Unknown:
    default:                     Serial.print(F("NA"));   break;
  }
}

void printOnOff(OutputCommand c) {
  Serial.print(c == OutputCommand::On ? F("ON") : F("OFF"));
}

void printSource(SourceSelect s) {
  Serial.print(s == SourceSelect::Switched ? F("SOLAR") : F("BATT"));
}
}  // namespace

Telemetry::Telemetry() : rxLen_(0), rxOverflow_(false) { rx_[0] = '\0'; }

bool Telemetry::begin(bool enabled) {
  status_.mode = enabled ? ModuleMode::Hardware : ModuleMode::Disabled;
  // FIX: mark the module ready BEFORE sending the start-up header.
  // sendHeader() checks status_.active(), so with the old order the header
  // was silently skipped at boot and the PC never received it.
  status_.initialized = enabled;
  if (enabled) {
    Serial.begin(Config::UART_BAUD_RATE);
    Serial.println(F("# HelioGrid started"));
    sendHeader();
  }
  return enabled;
}

void Telemetry::sendHeader() {
  if (!status_.active()) return;
  Serial.println(F("#HG,uptime_ms,ldr0,ldr1,ldr2,ldr3,pan_err_pct,tilt_err_pct,"
                   "pan_cmd_deg,tilt_cmd_deg,servos_on,solar_mV,solar_mA,"
                   "solar_mW,load_mV,load_mA,load_mW,bat_mV,bat_level,"
                   "crit_load,sec_load,source,cmd_valid,hw_enabled"));
}

void Telemetry::printField(bool valid, int32_t value) {
  Serial.print(',');
  if (valid) {
    Serial.print(value);
  } else {
    Serial.print(F("NA"));
  }
}

void Telemetry::sendStatus(const SystemState& s) {
  if (!status_.active()) return;

  Serial.print(F("HG,"));
  Serial.print(s.status.uptimeMs);

  for (uint8_t i = 0; i < Config::LDR_COUNT; ++i) {
    printField(s.light.valid, s.light.raw[i]);
  }

  printField(s.tracking.errorValid, s.tracking.panError);
  printField(s.tracking.errorValid, s.tracking.tiltError);
  printField(s.tracking.panCommand.valid, s.tracking.panCommand.angleDeg);
  printField(s.tracking.tiltCommand.valid, s.tracking.tiltCommand.angleDeg);
  printField(true, s.tracking.actuatorsEnabled ? 1 : 0);

  printField(s.power.solar.valid, s.power.solar.busVoltage_mV);
  printField(s.power.solar.valid, s.power.solar.current_mA);
  printField(s.power.solar.valid, s.power.solar.power_mW);
  printField(s.power.load.valid, s.power.load.busVoltage_mV);
  printField(s.power.load.valid, s.power.load.current_mA);
  printField(s.power.load.valid, s.power.load.power_mW);

  printField(s.battery.voltageValid, s.battery.voltage_mV);
  Serial.print(',');
  printLevel(s.battery.level);

  Serial.print(',');
  printOnOff(s.energy.criticalLoadCommand);
  Serial.print(',');
  printOnOff(s.energy.secondaryLoadCommand);
  Serial.print(',');
  printSource(s.energy.sourceCommand);
  printField(true, s.energy.commandsValid ? 1 : 0);
  printField(true, s.status.hardwareAccessEnabled ? 1 : 0);
  Serial.println();
}

void Telemetry::processIncoming(const SystemState& state) {
  if (!status_.active()) return;

  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;  // accept both "\n" and "\r\n"
    if (c == '\n') {
      if (rxOverflow_) {
        Serial.println(F("ERR line too long"));
      } else if (rxLen_ > 0) {
        rx_[rxLen_] = '\0';
        handleCommand(state);
      }
      rxLen_      = 0;
      rxOverflow_ = false;
      continue;
    }
    if (rxLen_ < RX_BUFFER_SIZE - 1) {
      rx_[rxLen_++] = c;
    } else {
      rxOverflow_ = true;  // drop the rest of this line
    }
  }
}

void Telemetry::handleCommand(const SystemState& state) {
  if (strcmp_P(rx_, PSTR("PING")) == 0) {
    Serial.println(F("PONG"));
  } else if (strcmp_P(rx_, PSTR("STATUS")) == 0) {
    sendStatus(state);
  } else if (strcmp_P(rx_, PSTR("HEADER")) == 0) {
    sendHeader();
  } else if (strcmp_P(rx_, PSTR("FAULTS")) == 0) {
    Serial.print(F("#FAULTS,"));
    Serial.println(state.status.faultFlags);
  } else if (strcmp_P(rx_, PSTR("HELP")) == 0) {
    Serial.println(F("# commands: PING STATUS HEADER FAULTS HELP"));
  } else {
    Serial.println(F("ERR unknown command"));
  }
}

const ModuleStatus& Telemetry::status() const { return status_; }
