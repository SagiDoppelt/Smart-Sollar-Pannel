/**
 * @file    Display.h
 * @brief   SSD1306 OLED status display over I2C (planned address 0x3C).
 *
 * Small built-in text driver (5x7 font in Flash, 21 chars x 8 lines on
 * 128x64). No framebuffer: text is written straight to the display, so it
 * costs almost no SRAM. Each update() redraws ONE line, keeping each call
 * short (~4 ms at 400 kHz) so tracking is not delayed.
 *
 * Invalid values are shown as "--", never as 0.
 * Only works in Hardware mode (it is an I2C device); Mock does nothing.
 */
#ifndef HELIOGRID_DISPLAY_H
#define HELIOGRID_DISPLAY_H

#include <stdint.h>
#include "SystemState.h"

class Display {
 public:
  Display();

  /// Hardware: initialises the SSD1306 and clears it.
  bool begin(ModuleMode requested);

  /// Redraws the next line of the status page.
  void update(const SystemState& state, uint32_t nowMs);

  const ModuleStatus& status() const;

  /// False when the last OLED write was not acknowledged (I2C problem).
  bool lastWriteOk() const;

 private:
  static constexpr uint8_t CHARS_PER_LINE = 21;  // 21 * 6 px = 126 px

  bool sendCommands(const uint8_t* cmds, uint8_t count);
  bool drawLine(uint8_t page, const char* text);
  void formatLine(uint8_t line, const SystemState& s, char* buf) const;

  ModuleStatus status_;
  uint8_t      nextLine_;
  bool         lastWriteOk_;
};

#endif  // HELIOGRID_DISPLAY_H
