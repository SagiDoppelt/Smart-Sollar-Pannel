/**
 * @file    LightSensors.cpp
 * @brief   LightSensors implementation: raw LDR acquisition (no filtering yet).
 */
#include "LightSensors.h"

namespace {
// LDR channel -> analog pin. Order follows Config::PIN_LDR_0..3.
// Physical position of each LDR on the head is still [VERIFY].
const uint8_t kLdrPins[Config::LDR_COUNT] = {
    Config::PIN_LDR_0, Config::PIN_LDR_1, Config::PIN_LDR_2, Config::PIN_LDR_3};

// Initial simulated reading: mid-scale of the 10-bit ADC (0..1023),
// i.e. "all four sensors see the same light".
constexpr uint16_t MOCK_DEFAULT_VALUE = 512;
}  // namespace

LightSensors::LightSensors() {
  for (uint8_t i = 0; i < Config::LDR_COUNT; ++i) {
    mockValues_[i] = MOCK_DEFAULT_VALUE;
  }
}

bool LightSensors::begin(ModuleMode requested) {
  status_.mode = Config::resolveMode(requested);

  switch (status_.mode) {
    case ModuleMode::Hardware:
      // Analog pins are inputs after reset; no pinMode() is required.
      // TODO: Choose ADC reference (default AVcc = 5 V) once wiring is verified.
      status_.initialized = true;
      break;
    case ModuleMode::Mock:
      status_.initialized = true;
      break;
    case ModuleMode::Disabled:
    default:
      status_.initialized = false;
      break;
  }
  return status_.initialized;
}

void LightSensors::update(LightState& out, uint32_t nowMs) {
  if (!status_.active()) {
    out.valid = false;
    return;
  }

  for (uint8_t i = 0; i < Config::LDR_COUNT; ++i) {
    if (status_.mode == ModuleMode::Hardware) {
      out.raw[i] = static_cast<uint16_t>(analogRead(kLdrPins[i]));
    } else {  // Mock
      out.raw[i] = mockValues_[i];
    }
  }

  out.timestampMs = nowMs;
  out.valid       = true;
  // TODO: Filtering / averaging (fixed-size, no dynamic memory).
}

void LightSensors::setMockReading(uint8_t channel, uint16_t value) {
  if (channel >= Config::LDR_COUNT) {
    return;  // Ignore out-of-range channel.
  }
  if (value > 1023) {
    value = 1023;  // Keep within the 10-bit ADC range.
  }
  mockValues_[channel] = value;
}

const ModuleStatus& LightSensors::status() const { return status_; }
