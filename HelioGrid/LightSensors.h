/**
 * @file    LightSensors.h
 * @brief   Acquisition of the 4 LDR light sensors (planned A0-A3).
 *
 * Produces raw readings, a moving average and a stuck-sensor mask into
 * LightState.
 *  - HARDWARE: analogRead() on Config::PIN_LDR_0..3 (0..1023 ADC counts).
 *  - MOCK:     copies values injected with setMockReading().
 *  - DISABLED: produces nothing; LightState stays invalid.
 * Reading an analog input is passive: it drives no pin.
 */
#ifndef HELIOGRID_LIGHT_SENSORS_H
#define HELIOGRID_LIGHT_SENSORS_H

#include <stdint.h>
#include "SystemState.h"

static_assert(Config::LDR_FILTER_WINDOW >= 1 && Config::LDR_FILTER_WINDOW <= 64,
              "LDR_FILTER_WINDOW must be 1..64 (16-bit running sum)");

class LightSensors {
 public:
  LightSensors();

  /// Applies the requested mode (via Config::resolveMode). No hardware access.
  bool begin(ModuleMode requested);

  /// Refreshes `out`. Leaves it invalid while not implemented / disabled.
  void update(LightState& out, uint32_t nowMs);

  /// Mock hook: inject a simulated reading for one channel (used by the
  /// PC simulator and tests; ignored in Hardware mode).
  void setMockReading(uint8_t channel, uint16_t value);

  /// Clears the moving-average history and the stuck counters.
  void resetFilter();

  /// Pure calculation, public so it can be tested on its own: is channel
  /// `ch` at an ADC rail while another channel clearly sees light?
  static bool looksStuck(const uint16_t raw[Config::LDR_COUNT], uint8_t ch);

  const ModuleStatus& status() const;

 private:
  void filterSample(const uint16_t raw[Config::LDR_COUNT],
                    uint16_t filtered[Config::LDR_COUNT]);
  uint8_t updateStuckMask(const uint16_t raw[Config::LDR_COUNT]);

  ModuleStatus status_;
  uint16_t     mockValues_[Config::LDR_COUNT];  ///< Used only in MOCK mode

  // Moving average: one circular buffer per channel. sum_ holds the sum of
  // the samples currently in the window (at most 1023 x window, so 16 bits
  // are enough for a window of up to 64 samples).
  uint16_t history_[Config::LDR_COUNT][Config::LDR_FILTER_WINDOW];
  uint16_t sum_[Config::LDR_COUNT];
  uint8_t  head_;    ///< next slot to overwrite
  uint8_t  count_;   ///< samples in the window (grows to LDR_FILTER_WINDOW)

  uint8_t  stuckCount_[Config::LDR_COUNT];  ///< consecutive "stuck" samples
};

#endif  // HELIOGRID_LIGHT_SENSORS_H
