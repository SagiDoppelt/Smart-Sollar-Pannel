/**
 * @file    LightSensors.h
 * @brief   Acquisition of the 4 LDR light sensors (planned A0-A3).
 *
 * Produces raw readings into LightState.
 *  - HARDWARE: analogRead() on Config::PIN_LDR_0..3 (0..1023 ADC counts).
 *  - MOCK:     copies values injected with setMockReading().
 *  - DISABLED: produces nothing; LightState stays invalid.
 * Reading an analog input is passive: it drives no pin.
 */
#ifndef HELIOGRID_LIGHT_SENSORS_H
#define HELIOGRID_LIGHT_SENSORS_H

#include <stdint.h>
#include "SystemState.h"

class LightSensors {
 public:
  LightSensors();

  /// Applies the requested mode (via Config::resolveMode). No hardware access.
  bool begin(ModuleMode requested);

  /// Refreshes `out`. Leaves it invalid while not implemented / disabled.
  void update(LightState& out, uint32_t nowMs);

  /// Future mock hook: inject a simulated reading for one channel.
  void setMockReading(uint8_t channel, uint16_t value);

  const ModuleStatus& status() const;

 private:
  ModuleStatus status_;
  uint16_t     mockValues_[Config::LDR_COUNT];  ///< Used only in MOCK mode

  // TODO: Filtering / averaging (next step).
};

#endif  // HELIOGRID_LIGHT_SENSORS_H
