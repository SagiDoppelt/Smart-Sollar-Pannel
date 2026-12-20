/**
 * @file    Config.h
 * @brief   HelioGrid compile-time configuration.
 *
 * Planned pin assignments, planned I2C addresses, UART settings, task
 * intervals, per-module operating modes and tuning values.
 *
 * Tags used in this file:
 *   [VERIFY]       planned wiring/address, must be checked on the hardware.
 *   [PROVISIONAL]  starting value chosen so the code works; NOT calibrated.
 *                  Tune during hardware tests.
 *
 * Constants are constexpr: they live in Flash / immediate operands and do
 * not consume SRAM unless their address is taken.
 */
#ifndef HELIOGRID_CONFIG_H
#define HELIOGRID_CONFIG_H

#include <Arduino.h>
#include <stdint.h>

// ---------------------------------------------------------------------------
// Module operating modes
// ---------------------------------------------------------------------------
enum class ModuleMode : uint8_t {
  Disabled = 0,  ///< Module inactive. No hardware access, produces no data.
  Mock     = 1,  ///< Simulated data / logic only. No hardware access.
  Hardware = 2   ///< Accesses real hardware (requires the interlock below).
};

namespace Config {

// ---------------------------------------------------------------------------
// Global hardware safety interlock
// ---------------------------------------------------------------------------
// Master switch, disabled by default. While false, no module may run in
// ModuleMode::Hardware, regardless of the per-module settings below.
// Set to true only when the hardware is wired and checked.
//
// HG_TEST_ONLY_FORCE_HARDWARE_ACCESS is defined ONLY by the PC unit tests
// (Simulator_and_Tests), which replace every pin, I2C and servo call with
// software mocks. It can never be enabled in an Arduino build: the #error
// below stops the compilation (ARDUINO is defined by every Arduino build).
#if defined(HG_TEST_ONLY_FORCE_HARDWARE_ACCESS)
#if defined(ARDUINO)
#error "HG_TEST_ONLY_FORCE_HARDWARE_ACCESS is for PC unit tests only"
#endif
constexpr bool HARDWARE_ACCESS_ENABLED = true;
#else
constexpr bool HARDWARE_ACCESS_ENABLED = false;
#endif

// ---------------------------------------------------------------------------
// Per-module modes
// ---------------------------------------------------------------------------
// Default setup runs on a bare Arduino Uno: sensors are simulated (Mock),
// the logic runs, telemetry prints over USB, and NO actuator is driven.
//
// To use real hardware: set HARDWARE_ACCESS_ENABLED = true and change the
// wanted modules to ModuleMode::Hardware, one module at a time.
constexpr ModuleMode MODE_LIGHT_SENSORS  = ModuleMode::Mock;
constexpr ModuleMode MODE_SERVOS         = ModuleMode::Disabled;  // actuator
constexpr ModuleMode MODE_TRACKER        = ModuleMode::Mock;      // logic
constexpr ModuleMode MODE_POWER_SENSORS  = ModuleMode::Mock;
constexpr ModuleMode MODE_BATTERY        = ModuleMode::Mock;      // logic
constexpr ModuleMode MODE_LOAD_CONTROL   = ModuleMode::Disabled;  // actuator
constexpr ModuleMode MODE_SOURCE_CONTROL = ModuleMode::Disabled;  // actuator
constexpr ModuleMode MODE_ENERGY_MANAGER = ModuleMode::Mock;      // logic
constexpr ModuleMode MODE_DISPLAY        = ModuleMode::Disabled;  // I2C device

// Telemetry uses the Uno's own USB serial port, which drives no external
// hardware, so it is controlled by this flag instead of the interlock.
constexpr bool TELEMETRY_ENABLED = true;

/// Returns the mode a module is actually allowed to run in.
/// A Hardware request is downgraded to Disabled while the interlock is off.
constexpr ModuleMode resolveMode(ModuleMode requested) {
  return (requested == ModuleMode::Hardware && !HARDWARE_ACCESS_ENABLED)
             ? ModuleMode::Disabled
             : requested;
}

// ---------------------------------------------------------------------------
// Planned pin assignments  [VERIFY all against the actual wiring]
// ---------------------------------------------------------------------------
constexpr uint8_t LDR_COUNT = 4;

// LDR layout on the sensor head, seen from the front (facing the sun):
//     LDR0 (A0) top-left     | LDR1 (A1) top-right
//     LDR2 (A2) bottom-left  | LDR3 (A3) bottom-right
// [VERIFY] Change these pins if the physical layout differs.
constexpr uint8_t PIN_LDR_0 = A0;  // top-left
constexpr uint8_t PIN_LDR_1 = A1;  // top-right
constexpr uint8_t PIN_LDR_2 = A2;  // bottom-left
constexpr uint8_t PIN_LDR_3 = A3;  // bottom-right

// Fixed by the ATmega328P TWI peripheral; documented only. Wire uses these
// implicitly. Do not use A4/A5 as analog inputs.
constexpr uint8_t PIN_I2C_SDA = A4;
constexpr uint8_t PIN_I2C_SCL = A5;

constexpr uint8_t PIN_SERVO_PAN  = 9;   // [VERIFY]
constexpr uint8_t PIN_SERVO_TILT = 10;  // [VERIFY]

constexpr uint8_t PIN_CRITICAL_LOAD_MOSFET  = 5;  // [VERIFY]
constexpr uint8_t PIN_SECONDARY_LOAD_MOSFET = 6;  // [VERIFY]
constexpr uint8_t PIN_SOURCE_RELAY          = 7;  // [VERIFY]

// ---------------------------------------------------------------------------
// Planned I2C addresses (7-bit)  [VERIFY with an I2C scan before use]
// ---------------------------------------------------------------------------
constexpr uint8_t I2C_ADDR_INA219_SOLAR = 0x40;
constexpr uint8_t I2C_ADDR_INA219_LOAD  = 0x41;  // requires A0 address strap
constexpr uint8_t I2C_ADDR_OLED         = 0x3C;

// ---------------------------------------------------------------------------
// UART (PC application link)
// ---------------------------------------------------------------------------
constexpr uint32_t UART_BAUD_RATE = 115200UL;

// ---------------------------------------------------------------------------
// Task intervals [ms]  [PROVISIONAL]
// ---------------------------------------------------------------------------
constexpr uint32_t INTERVAL_LIGHT_MS     = 50UL;
constexpr uint32_t INTERVAL_TRACKING_MS  = 50UL;
constexpr uint32_t INTERVAL_POWER_MS     = 200UL;
constexpr uint32_t INTERVAL_BATTERY_MS   = 1000UL;
constexpr uint32_t INTERVAL_ENERGY_MS    = 500UL;
constexpr uint32_t INTERVAL_DISPLAY_MS   = 60UL;   // one OLED line per run (8 lines = ~0.5 s)
constexpr uint32_t INTERVAL_TELEMETRY_MS = 1000UL;

// ---------------------------------------------------------------------------
// Servos (MG90S)  [PROVISIONAL]
// ---------------------------------------------------------------------------
constexpr uint8_t  SERVO_PAN_MIN_DEG   = 10;
constexpr uint8_t  SERVO_PAN_MAX_DEG   = 170;
constexpr uint8_t  SERVO_TILT_MIN_DEG  = 10;
constexpr uint8_t  SERVO_TILT_MAX_DEG  = 170;
constexpr uint8_t  SERVO_HOME_DEG      = 90;    // start / park position
constexpr uint16_t SERVO_MIN_PULSE_US  = 500;   // MG90S typical range
constexpr uint16_t SERVO_MAX_PULSE_US  = 2400;

// ---------------------------------------------------------------------------
// Tracking  [PROVISIONAL]
// ---------------------------------------------------------------------------
// Axis error = (sideA - sideB) * 100 / total light, in percent (-100..100).
// The PID turns that error into an angle step (degrees) per tracking update.
constexpr float   PID_PAN_KP  = 0.05f;
constexpr float   PID_PAN_KI  = 0.0f;
constexpr float   PID_PAN_KD  = 0.0f;
constexpr float   PID_TILT_KP = 0.05f;
constexpr float   PID_TILT_KI = 0.0f;
constexpr float   PID_TILT_KD = 0.0f;
constexpr float   TRACK_MAX_STEP_DEG    = 2.0f;  // PID output limit per update
constexpr uint8_t TRACK_DEADBAND_PCT    = 3;     // ignore errors below this
constexpr uint16_t TRACK_MIN_TOTAL_LIGHT = 200;  // sum of 4 LDRs; darker = hold
// +1 or -1: flips the direction if the head moves away from the light.
constexpr int8_t  PAN_DIRECTION  = 1;
constexpr int8_t  TILT_DIRECTION = 1;

// ---------------------------------------------------------------------------
// LDR filtering and fault detection  [PROVISIONAL]
// ---------------------------------------------------------------------------
// Moving average over the last N samples of each LDR (circular buffer).
// At INTERVAL_LIGHT_MS = 50 ms, 4 samples = 200 ms window. 1 = no filtering.
constexpr uint8_t LDR_FILTER_WINDOW = 4;

// Stuck-sensor detection: one LDR stays at an ADC rail while another LDR
// clearly sees light. ASSUMED divider: LDR between 5 V and the pin, fixed
// resistor to GND (more light = higher reading, as the tracker expects).
// Then a broken / unplugged LDR reads ~0, so only the LOW check is on.
// [VERIFY] the divider orientation; if the LDR is on the GND side, a broken
// LDR reads ~1023: enable the HIGH check and disable the LOW check.
constexpr bool     LDR_FAULT_DETECT_LOW   = true;
constexpr bool     LDR_FAULT_DETECT_HIGH  = false;
constexpr uint16_t LDR_FAULT_LOW_RAW      = 3;     // reading <= this = rail
constexpr uint16_t LDR_FAULT_HIGH_RAW     = 1020;  // reading >= this = rail
constexpr uint16_t LDR_FAULT_OTHER_LIT_RAW = 200;  // "clearly lit" neighbour
constexpr uint8_t  LDR_FAULT_PERSIST_SAMPLES = 20; // 20 x 50 ms = 1 s

// ---------------------------------------------------------------------------
// INA219 power sensors  [PROVISIONAL]
// ---------------------------------------------------------------------------
// Common INA219 modules use a 0.1 ohm shunt. With calibration 4096:
//   current LSB = 0.1 mA, power LSB = 2 mW, range about +-3.2 A, 32 V bus.
constexpr uint16_t INA219_CONFIG_VALUE = 0x399F;  // 32 V, /8 gain, 12-bit, continuous
constexpr uint16_t INA219_CALIBRATION  = 4096;

// ---------------------------------------------------------------------------
// Battery (one 18650 Li-ion cell assumed)  [PROVISIONAL]
// ---------------------------------------------------------------------------
// Battery voltage is taken from the LOAD INA219 bus voltage, assuming that
// sensor sits between the battery and the voltage converter.  [VERIFY]
constexpr int32_t BATTERY_FULL_MV     = 4050;  // "Full" shown from 4.15 V up (with hysteresis)
constexpr int32_t BATTERY_LOW_MV      = 3400;  // below: shed secondary load
constexpr int32_t BATTERY_CRITICAL_MV = 3200;  // below: shed all loads
constexpr int32_t BATTERY_HYSTERESIS_MV = 100; // needed to return a level up

// ---------------------------------------------------------------------------
// Energy management  [PROVISIONAL]
// ---------------------------------------------------------------------------
// Relay "Switched" = feed from solar, "Rest" = feed from battery.  [VERIFY]
constexpr int32_t  SOLAR_SURPLUS_ON_MW   = 500;   // switch to solar above this surplus
constexpr int32_t  SOLAR_SURPLUS_OFF_MW  = 100;   // back to battery below this
constexpr uint32_t SOURCE_MIN_SWITCH_MS  = 10000UL;  // protects relay contacts

// ---------------------------------------------------------------------------
// Output drive levels  [PROVISIONAL]  [VERIFY]
// ---------------------------------------------------------------------------
// Logic-level N-channel MOSFET on the low side: HIGH = load ON.
constexpr bool MOSFET_ACTIVE_HIGH = true;
// Relay driven through a transistor: HIGH = coil energized.
// NOTE: many ready-made relay modules are active LOW; set false for those.
constexpr bool RELAY_ACTIVE_HIGH  = true;

// ---------------------------------------------------------------------------
// OLED  [PROVISIONAL]
// ---------------------------------------------------------------------------
constexpr uint8_t OLED_WIDTH  = 128;
constexpr uint8_t OLED_HEIGHT = 64;   // 64 or 32  [VERIFY]

// ---------------------------------------------------------------------------
// Mock (simulated) values used when sensors run in ModuleMode::Mock
// ---------------------------------------------------------------------------
constexpr int32_t MOCK_SOLAR_MV = 6000;
constexpr int32_t MOCK_SOLAR_MA = 150;
constexpr int32_t MOCK_LOAD_MV  = 3700;  // also the simulated battery voltage
constexpr int32_t MOCK_LOAD_MA  = 100;

}  // namespace Config

#endif  // HELIOGRID_CONFIG_H
