/**
 * @file    SystemState.h
 * @brief   Shared data structures describing the HelioGrid system state.
 *
 * Design rules:
 *  - Every measurement carries a validity flag. A value is meaningful ONLY
 *    when its flag is true. Missing data is never a "valid zero".
 *  - Commanded actuator values (what the firmware asked for) are kept
 *    separate from independently measured values (what sensors report).
 *  - No battery State of Charge field exists, because nothing measures it.
 *  - Plain structs, fixed sizes, no dynamic memory.
 */
#ifndef HELIOGRID_SYSTEM_STATE_H
#define HELIOGRID_SYSTEM_STATE_H

#include <stdint.h>
#include "Config.h"

// ---------------------------------------------------------------------------
// Module availability
// ---------------------------------------------------------------------------
struct ModuleStatus {
  ModuleMode mode  = ModuleMode::Disabled;  ///< Mode actually in effect
  bool initialized = false;                 ///< begin() completed successfully

  /// True when the module may run: enabled AND successfully initialised.
  bool active() const {
    return mode != ModuleMode::Disabled && initialized;
  }
};

// ---------------------------------------------------------------------------
// Light sensors (measured)
// ---------------------------------------------------------------------------
struct LightState {
  uint16_t raw[Config::LDR_COUNT] = {};       ///< ADC counts; only if valid
  uint16_t filtered[Config::LDR_COUNT] = {};  ///< moving average of raw[]
  bool     valid       = false;
  /// Bit i set = LDR i looks stuck (see Config LDR_FAULT_*). raw[] is still
  /// a real measurement, but the tracker must not use it while non-zero.
  uint8_t  faultMask   = 0;
  uint32_t timestampMs = 0;                   ///< millis() of last valid sample
};

// ---------------------------------------------------------------------------
// Tracking
// ---------------------------------------------------------------------------
/// Commanded servo position. This is what the firmware requested, NOT a
/// measured position.
struct AxisCommand {
  uint8_t angleDeg = 0;      ///< Only meaningful if valid
  bool    valid    = false;  ///< A command has been produced
};

struct TrackingState {
  // Commanded (outputs)
  AxisCommand panCommand;
  AxisCommand tiltCommand;
  bool actuatorsEnabled = false;  ///< Servos attached and allowed to move

  // Derived from measured light values (PID inputs)
  int16_t  panError    = 0;      ///< Only meaningful if errorValid
  int16_t  tiltError   = 0;      ///< Only meaningful if errorValid
  bool     errorValid  = false;
  uint32_t timestampMs = 0;

  // NOTE: MG90S servos provide no position feedback, so there is no
  // measured angle. TODO: Add measured fields only if feedback is added.
};

// ---------------------------------------------------------------------------
// Power measurement (INA219 channels, measured)
// ---------------------------------------------------------------------------
struct PowerChannel {
  int32_t  busVoltage_mV = 0;      ///< Only meaningful if valid
  int32_t  current_mA    = 0;      ///< Only meaningful if valid
  int32_t  power_mW      = 0;      ///< Only meaningful if valid
  bool     valid         = false;
  uint32_t timestampMs   = 0;
  // Units: mV, mA (0.1 mA truncated), mW (2 mW steps) from the INA219 driver.
};

struct PowerState {
  PowerChannel solar;  ///< Solar INA219 (planned 0x40)
  PowerChannel load;   ///< Load INA219 (planned 0x41)
};

// ---------------------------------------------------------------------------
// Battery (measured)
// ---------------------------------------------------------------------------
/// Voltage band derived from thresholds in Config.h. This is NOT a State of
/// Charge measurement; it only says which voltage band the cell is in.
enum class BatteryLevel : uint8_t { Unknown = 0, Critical, Low, Normal, Full };

struct BatteryState {
  int32_t      voltage_mV   = 0;      ///< Only meaningful if voltageValid
  bool         voltageValid = false;
  BatteryLevel level        = BatteryLevel::Unknown;
  uint32_t     timestampMs  = 0;

  // NOTE: State of Charge is intentionally absent: no SoC measurement exists.
  // TODO: Charger status signals, if the charging module exposes them.
};

// ---------------------------------------------------------------------------
// Energy management (commanded outputs)
// ---------------------------------------------------------------------------
/// Logical intent for an output, independent of electrical drive level
/// (active HIGH/LOW is not yet verified).
enum class OutputCommand : uint8_t { Off = 0, On = 1 };

/// Logical relay intent. "Rest" = relay coil de-energized. Which power
/// source each position selects is not yet defined. [VERIFY] wiring.
enum class SourceSelect : uint8_t { Rest = 0, Switched = 1 };

struct EnergyState {
  // Commanded (decided by EnergyManager)
  OutputCommand criticalLoadCommand  = OutputCommand::Off;
  OutputCommand secondaryLoadCommand = OutputCommand::Off;
  SourceSelect  sourceCommand        = SourceSelect::Rest;
  bool          commandsValid        = false;  ///< A decision was produced

  // Whether commands were actually driven to the pins (true only in
  // Hardware mode).
  bool loadOutputsApplied  = false;
  bool sourceOutputApplied = false;

  uint32_t timestampMs = 0;

  // NOTE: The measured effect of these commands comes from PowerState.load,
  // not from this struct.
};

// ---------------------------------------------------------------------------
// System status
// ---------------------------------------------------------------------------
/// Bits of SystemStatus::faultFlags. Reported by the FAULTS command.
/// A bit is set while the condition is present and cleared when it is gone.
enum FaultBit : uint16_t {
  FAULT_LDR_STUCK      = 1u << 0,  ///< an LDR looks stuck at an ADC rail
  FAULT_SOLAR_SENSOR   = 1u << 1,  ///< solar INA219 gives no valid data
  FAULT_LOAD_SENSOR    = 1u << 2,  ///< load INA219 gives no valid data
  FAULT_BATTERY_UNKNOWN = 1u << 3, ///< no battery voltage -> loads forced OFF
  FAULT_DISPLAY        = 1u << 4   ///< last OLED write was not acknowledged
};

struct SystemStatus {
  ModuleStatus lightSensors;
  ModuleStatus panServo;
  ModuleStatus tiltServo;
  ModuleStatus tracker;
  ModuleStatus powerSensors;
  ModuleStatus battery;
  ModuleStatus loadControl;
  ModuleStatus sourceControl;
  ModuleStatus energyManager;
  ModuleStatus display;
  ModuleStatus telemetry;

  bool     hardwareAccessEnabled = false;
  uint32_t uptimeMs              = 0;
  uint16_t faultFlags            = 0;  ///< FaultBit values, rebuilt every loop
};

// ---------------------------------------------------------------------------
// Aggregate (exactly one instance, owned by HelioGrid.ino)
// ---------------------------------------------------------------------------
struct SystemState {
  LightState    light;
  TrackingState tracking;
  PowerState    power;
  BatteryState  battery;
  EnergyState   energy;
  SystemStatus  status;
};

#endif  // HELIOGRID_SYSTEM_STATE_H
