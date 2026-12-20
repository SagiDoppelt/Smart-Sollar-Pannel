/**
 * @file    Telemetry.h
 * @brief   UART link to the external PC application (115200 baud, USB).
 *
 * Output: one CSV line per interval, starting with "HG,". A header line
 * starting with "#HG," names the fields. Invalid values are sent as "NA",
 * never as 0, so the PC application can tell "missing" from "zero".
 *
 * Input: text commands ending with a newline:
 *   PING   -> PONG
 *   STATUS -> send one status line now
 *   HEADER -> send the header line
 *   FAULTS -> "#FAULTS,<faultFlags as decimal>" (see FaultBit)
 *   HELP   -> list commands
 * Replies that are not telemetry start with '#', "PONG" or "ERR", so the
 * PC application never mistakes them for data.
 */
#ifndef HELIOGRID_TELEMETRY_H
#define HELIOGRID_TELEMETRY_H

#include <stdint.h>
#include "SystemState.h"

class Telemetry {
 public:
  Telemetry();

  /// Starts Serial when `enabled`. The UART is the Uno's own USB port, so
  /// this is not gated by the hardware interlock.
  bool begin(bool enabled);

  void sendHeader();

  /// Transmits one telemetry line built from `state`.
  void sendStatus(const SystemState& state);

  /// Non-blocking: reads available bytes and handles complete commands.
  void processIncoming(const SystemState& state);

  const ModuleStatus& status() const;

 private:
  void handleCommand(const SystemState& state);
  static void printField(bool valid, int32_t value);

  static constexpr uint8_t RX_BUFFER_SIZE = 24;

  ModuleStatus status_;
  char    rx_[RX_BUFFER_SIZE];
  uint8_t rxLen_;
  bool    rxOverflow_;
};

#endif  // HELIOGRID_TELEMETRY_H
