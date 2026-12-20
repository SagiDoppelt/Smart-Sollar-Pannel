/**
 * @file    PowerSensors.cpp
 * @brief   PowerSensors implementation with a minimal INA219 driver.
 */
#include "PowerSensors.h"
#include <Wire.h>

namespace {
// INA219 register map
constexpr uint8_t REG_CONFIG      = 0x00;
constexpr uint8_t REG_BUS_VOLTAGE = 0x02;
constexpr uint8_t REG_POWER       = 0x03;
constexpr uint8_t REG_CURRENT     = 0x04;
constexpr uint8_t REG_CALIBRATION = 0x05;

bool writeRegister(uint8_t address, uint8_t reg, uint16_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(static_cast<uint8_t>(value >> 8));    // MSB first
  Wire.write(static_cast<uint8_t>(value & 0xFF));
  return Wire.endTransmission() == 0;               // 0 = ACK received
}

bool readRegister(uint8_t address, uint8_t reg, uint16_t& value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) {
    return false;
  }
  if (Wire.requestFrom(address, static_cast<uint8_t>(2)) != 2) {
    return false;
  }
  const uint8_t msb = static_cast<uint8_t>(Wire.read());
  const uint8_t lsb = static_cast<uint8_t>(Wire.read());
  value = (static_cast<uint16_t>(msb) << 8) | lsb;
  return true;
}

void fillMock(PowerChannel& ch, int32_t mV, int32_t mA, uint32_t nowMs) {
  ch.busVoltage_mV = mV;
  ch.current_mA    = mA;
  // Like the INA219 power register: magnitude only (never negative).
  const int32_t p  = mV * mA / 1000;
  ch.power_mW      = (p < 0) ? -p : p;
  ch.valid         = true;
  ch.timestampMs   = nowMs;
}
}  // namespace

PowerSensors::PowerSensors()
    : solarPresent_(false), loadPresent_(false),
      mockSolar_{Config::MOCK_SOLAR_MV, Config::MOCK_SOLAR_MA, true},
      mockLoad_{Config::MOCK_LOAD_MV, Config::MOCK_LOAD_MA, true} {}

void PowerSensors::setMockReading(bool solarChannel, int32_t mV, int32_t mA,
                                  bool valid) {
  MockChannel& m = solarChannel ? mockSolar_ : mockLoad_;
  m.mV    = mV;
  m.mA    = mA;
  m.valid = valid;
}

bool PowerSensors::solarPresent() const { return solarPresent_; }
bool PowerSensors::loadPresent() const { return loadPresent_; }

bool PowerSensors::begin(ModuleMode requested) {
  status_.mode = Config::resolveMode(requested);

  if (status_.mode == ModuleMode::Hardware) {
    Wire.begin();
    Wire.setClock(400000UL);           // INA219 and SSD1306 support 400 kHz
    Wire.setWireTimeout(3000, true);   // never hang if the bus gets stuck
    solarPresent_ = initDevice(Config::I2C_ADDR_INA219_SOLAR);
    loadPresent_  = initDevice(Config::I2C_ADDR_INA219_LOAD);
  }

  // The module itself is ready even if a sensor is missing; that channel is
  // simply reported invalid until the sensor answers.
  status_.initialized = (status_.mode != ModuleMode::Disabled);
  return status_.initialized;
}

bool PowerSensors::initDevice(uint8_t address) {
  return writeRegister(address, REG_CONFIG, Config::INA219_CONFIG_VALUE) &&
         writeRegister(address, REG_CALIBRATION, Config::INA219_CALIBRATION);
}

bool PowerSensors::readDevice(uint8_t address, PowerChannel& ch) {
  uint16_t busRaw = 0, currentRaw = 0, powerRaw = 0;
  if (!readRegister(address, REG_BUS_VOLTAGE, busRaw) ||
      !readRegister(address, REG_CURRENT, currentRaw) ||
      !readRegister(address, REG_POWER, powerRaw)) {
    return false;
  }
  if (busRaw & 0x0001) {
    return false;  // OVF bit: current/power calculation overflowed.
  }
  // Bus voltage: bits 15..3, 4 mV per bit.
  ch.busVoltage_mV = static_cast<int32_t>(busRaw >> 3) * 4;
  // Current: signed, 0.1 mA per bit (calibration 4096, 0.1 ohm shunt).
  ch.current_mA = static_cast<int32_t>(static_cast<int16_t>(currentRaw)) / 10;
  // Power: unsigned, 2 mW per bit.
  ch.power_mW = static_cast<int32_t>(powerRaw) * 2;
  return true;
}

void PowerSensors::updateChannel(uint8_t address, bool& present,
                                 PowerChannel& ch, uint32_t nowMs) {
  if (!present) {
    present = initDevice(address);  // re-probe a missing sensor
  }
  if (present && readDevice(address, ch)) {
    ch.valid       = true;
    ch.timestampMs = nowMs;
  } else {
    ch.valid = false;
    present  = false;  // force re-init (also restores calibration after a reset)
  }
}

void PowerSensors::update(PowerState& out, uint32_t nowMs) {
  if (!status_.active()) {
    out.solar.valid = false;
    out.load.valid  = false;
    return;
  }

  if (status_.mode == ModuleMode::Mock) {
    if (mockSolar_.valid) {
      fillMock(out.solar, mockSolar_.mV, mockSolar_.mA, nowMs);
    } else {
      out.solar.valid = false;
    }
    if (mockLoad_.valid) {
      fillMock(out.load, mockLoad_.mV, mockLoad_.mA, nowMs);
    } else {
      out.load.valid = false;
    }
    return;
  }

  updateChannel(Config::I2C_ADDR_INA219_SOLAR, solarPresent_, out.solar, nowMs);
  updateChannel(Config::I2C_ADDR_INA219_LOAD, loadPresent_, out.load, nowMs);
  // TODO(tune): A power-on reset of the INA219 clears calibration and makes
  //             current read 0 while still answering. Detect by reading back
  //             REG_CALIBRATION periodically if this shows up in tests.
}

const ModuleStatus& PowerSensors::status() const { return status_; }
