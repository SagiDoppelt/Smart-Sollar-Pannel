/**
 * @file    Wire.h  (PC MOCK)
 * @brief   Software I2C bus with simulated devices, so the firmware's own
 *          INA219 and SSD1306 drivers run unchanged on the PC.
 *
 *  - Fake INA219: 16-bit register file (config, bus voltage, power,
 *    current, calibration). The test sets what the "chip" reports with
 *    mock::ina219SetRaw() or mock::ina219SetPhysical().
 *  - Fake SSD1306: accepts every byte and counts them.
 *  - Any device can be made absent (NACK), to test sensor failures.
 * TEST CODE ONLY.
 */
#ifndef HG_MOCK_WIRE_H
#define HG_MOCK_WIRE_H

#include <stddef.h>
#include <stdint.h>

namespace mock {
struct Ina219 {
  bool     present = false;
  uint16_t reg[6]  = {};     ///< registers 0..5
  uint8_t  pointer = 0;      ///< register pointer (last written reg index)
  uint32_t writes  = 0;      ///< register writes received
};
extern Ina219   ina[2];          ///< [0] = 0x40 (solar), [1] = 0x41 (load)
extern bool     oledPresent;     ///< SSD1306 at 0x3C
extern uint32_t oledBytes;
extern uint32_t i2cTransactions;
void wireReset();
/// Sets raw register values as the chip would report them.
void ina219SetRaw(int idx, uint16_t busReg, int16_t currentReg, uint16_t powerReg);
/// Converts physical values with the firmware's calibration (0.1 mA/bit
/// current, 2 mW/bit power, 4 mV/bit bus) into raw registers.
void ina219SetPhysical(int idx, int32_t mV, int32_t mA);
}  // namespace mock

class TwoWire {
 public:
  void    begin();
  void    setClock(uint32_t hz);
  void    setWireTimeout(uint32_t us, bool reset);
  void    beginTransmission(uint8_t address);
  size_t  write(uint8_t b);
  uint8_t endTransmission();
  uint8_t requestFrom(uint8_t address, uint8_t count);
  int     read();
  int     available();

 private:
  uint8_t address_ = 0;
  uint8_t tx_[40]  = {};
  uint8_t txLen_   = 0;
  uint8_t rx_[4]   = {};
  uint8_t rxLen_   = 0;
  uint8_t rxPos_   = 0;
};

extern TwoWire Wire;

#endif  // HG_MOCK_WIRE_H
