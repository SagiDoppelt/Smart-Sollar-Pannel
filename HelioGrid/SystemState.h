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
  uint16_t raw[Config::LDR_COUNT] = {};  ///< ADC counts; only if valid
  bool     valid       = false;
  uint32_t timestampMs = 0;              ///< millis() of last valid sample
  // TODO: Add filtered values once filtering is designed.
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
  uint16_t faultFlags            = 0;  // TODO: Define fault bit meanings.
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
