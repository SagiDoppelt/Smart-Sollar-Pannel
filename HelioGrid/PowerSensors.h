/**
 * @file    PowerSensors.h
 * @brief   Two INA219 power monitors over I2C (planned solar 0x40, load 0x41).
 *
 * Fills PowerState.solar and PowerState.load.
 *  - HARDWARE: small register-level INA219 driver using Wire (no external
 *              library). A missing/unresponsive sensor marks its channel
 *              invalid and is re-probed on the next update.
 *  - MOCK:     simulated values: Config.h defaults, or values injected with
 *              setMockReading() by the PC simulator / tests.
 */
#ifndef HELIOGRID_POWER_SENSORS_H
#define HELIOGRID_POWER_SENSORS_H

#include <stdint.h>
#include "SystemState.h"

class PowerSensors {
 public:
  PowerSensors();

  bool begin(ModuleMode requested);

  /// Refreshes both channels.
  void update(PowerState& out, uint32_t nowMs);

  const ModuleStatus& status() const;

  /// Mock hook (ignored in Hardware mode): sets the simulated reading of
  /// one channel. valid = false simulates a sensor that does not answer.
  void setMockReading(bool solarChannel, int32_t mV, int32_t mA,
                      bool valid = true);

  /// Hardware mode: true while the sensor answers on the I2C bus.
  bool solarPresent() const;
  bool loadPresent() const;

 private:
  struct MockChannel {
    int32_t mV;
    int32_t mA;
    bool    valid;
  };

  /// Writes config + calibration to one INA219. Returns true on ACK.
  static bool initDevice(uint8_t address);
  /// Reads one INA219 into `ch`. Returns true if the reading is valid.
  static bool readDevice(uint8_t address, PowerChannel& ch);

  void updateChannel(uint8_t address, bool& present, PowerChannel& ch,
                     uint32_t nowMs);

  ModuleStatus status_;
  bool solarPresent_;
  bool loadPresent_;
  MockChannel mockSolar_;
  MockChannel mockLoad_;
};

#endif  // HELIOGRID_POWER_SENSORS_H
