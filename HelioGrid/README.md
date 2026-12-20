# HelioGrid firmware

Smart solar tracking and energy management system for **Arduino Uno R3**
(ATmega328P, 2 KB SRAM, 32 KB Flash), built in Arduino IDE.

**Stage: first full implementation with PROVISIONAL values.** All modules
are implemented. Tuning values (PID gains, servo limits, battery
thresholds, drive polarity, INA219 calibration...) are starting guesses
marked `[PROVISIONAL]` in `Config.h`, to be tuned during hardware tests.
Wiring and addresses marked `[VERIFY]` are still unverified.

## Running it

Open `HelioGrid/HelioGrid.ino` in Arduino IDE, select
**Tools > Board > Arduino Uno**, upload, then open **Serial Monitor** at
**115200 baud** with line ending **Newline**.

The default configuration works on a bare Uno with nothing connected:
sensors are simulated (Mock), all logic runs, a CSV line is printed every
second, and **no actuator is driven**.

## Module modes and the hardware interlock

Each module has a `ModuleMode`: `Disabled`, `Mock` (simulation / logic
only) or `Hardware`. Modes are set in `Config.h`.

`Config::HARDWARE_ACCESS_ENABLED` (default `false`) is a master interlock:
while false, any `Hardware` request is downgraded to `Disabled`, so no pin
is driven and no I2C traffic happens.

Default modes:

| Module          | Default  | Notes |
|-----------------|----------|-------|
| LightSensors    | Mock     | all four LDRs read 512 |
| ServoMotor      | Disabled | actuator |
| DualAxisTracker | Mock     | logic runs, servos only commanded |
| PowerSensors    | Mock     | fixed values from `Config.h` |
| BatteryMonitor  | Mock     | logic (uses load INA219 voltage) |
| EnergyManager   | Mock     | logic |
| LoadControl     | Disabled | actuator |
| SourceControl   | Disabled | actuator |
| Display         | Disabled | I2C device |
| Telemetry       | on       | Uno's own USB port, `TELEMETRY_ENABLED` |

To bring up hardware: set `HARDWARE_ACCESS_ENABLED = true`, then switch
modules to `Hardware` **one at a time**.

## Directory layout

```
HelioGrid/
├── HelioGrid.ino          main sketch: state, instances, setup(), loop()
├── Config.h               pins, addresses, intervals, modes, tuning values
├── SystemState.h          shared data structures
├── Scheduler.h/.cpp       PeriodicTask: rollover-safe millis() timer
├── LightSensors.h/.cpp    4 x LDR via analogRead / mock
├── ServoMotor.h/.cpp      one MG90S servo (Servo library), clamped angle
├── PIDController.h/.cpp   PID with output clamp and anti-windup
├── DualAxisTracker.h/.cpp LDR halves -> axis error % -> PID -> servo angle
├── PowerSensors.h/.cpp    2 x INA219, own register-level driver
├── BatteryMonitor.h/.cpp  battery voltage band with hysteresis (no SoC)
├── LoadControl.h/.cpp     critical + secondary load MOSFETs
├── SourceControl.h/.cpp   source switching relay
├── EnergyManager.h/.cpp   load shedding + source selection
├── Display.h/.cpp         SSD1306 text driver, no framebuffer
├── Telemetry.h/.cpp       CSV telemetry + text commands over UART
└── README.md
```

## Data flow

```
LightSensors  -> light    -> DualAxisTracker -> tracking (servo commands)
PowerSensors  -> power    -> BatteryMonitor  -> battery
power+battery -> EnergyManager -> energy (commands)
energy        -> LoadControl, SourceControl (apply to pins)
SystemState   -> Display, Telemetry (read-only)
```

`Config.h <- SystemState.h <- every module`. `DualAxisTracker` uses
`ServoMotor` and `PIDController`. No circular dependencies.

## Control rules (provisional)

- **Tracking:** pan error = (right - left) * 100 / total light, tilt error
  = (top - bottom) * 100 / total. Errors under 3 % are ignored. Too dark
  (total < 200) or invalid data: hold position.
- **Loads:** battery Critical (< 3.2 V): all off. Low (< 3.4 V): secondary
  off. Normal/Full: both on. No battery data: no decision, loads off.
  Rising back a level needs +0.1 V (hysteresis).
- **Source relay:** to solar when solar power exceeds load power by
  500 mW, back to battery under 100 mW, at most one switch per 10 s.

## Telemetry (PC link)

Header line, then one line per second. Missing values are `NA`, never 0.

```
#HG,uptime_ms,ldr0,ldr1,ldr2,ldr3,pan_err_pct,tilt_err_pct,pan_cmd_deg,tilt_cmd_deg,servos_on,solar_mV,solar_mA,solar_mW,load_mV,load_mA,load_mW,bat_mV,bat_level,crit_load,sec_load,source,cmd_valid,hw_enabled
HG,3000,512,512,512,512,0,0,90,90,0,6000,150,900,3700,100,370,3700,NORM,ON,ON,SOLAR,1,0
```

Commands (end with newline): `PING`, `STATUS`, `HEADER`, `FAULTS`, `HELP`.
`FAULTS` answers `#FAULTS,<n>`, where `<n>` is the fault bit mask
(1 stuck LDR, 2 solar sensor, 4 load sensor, 8 battery unknown, 16 display).
The full contract is in [../COMMUNICATION_PROTOCOL.md](../COMMUNICATION_PROTOCOL.md).

The header is printed at every boot (this was broken before the V&V work:
`Telemetry::begin` set `initialized` after trying to send it).

## Libraries

Only libraries bundled with Arduino IDE: `Servo` (uses Timer1, so
`analogWrite()` is unavailable on D9/D10, which the servos use anyway) and
`Wire`. INA219 and SSD1306 use small built-in drivers to save Flash and
SRAM (no 1 KB OLED framebuffer).

## Memory and timing rules

- No dynamic allocation, no `String`, no `delay()` in our code.
- Fixed text in Flash (`F()`, `PSTR`, `PROGMEM`).
- Scheduling uses `(uint32_t)(now - last) >= interval` (rollover-safe).
- The OLED redraws one line per call (~4 ms) so tracking is not delayed.
- I2C has a 3 ms timeout so a stuck bus cannot freeze the loop.

## Hardware bring-up checklist

1. Verify every `[VERIFY]` item in `Config.h` against the wiring.
2. Run an I2C scan to confirm 0x40, 0x41 and 0x3C.
3. Check MOSFET and relay drive levels (`MOSFET_ACTIVE_HIGH`,
   `RELAY_ACTIVE_HIGH`); many relay modules are active LOW.
4. Check servo limits by hand before attaching; flip `PAN_DIRECTION` /
   `TILT_DIRECTION` if the head moves away from the light.
5. Enable one module at a time, then tune the `[PROVISIONAL]` values.

## LDR filtering and fault flags

`LightSensors` keeps a moving average of `LDR_FILTER_WINDOW` samples per
channel (`light.filtered`); the tracker uses the filtered values. A channel
that reads near 0 for `LDR_FAULT_PERSIST_SAMPLES` samples in a row while
another LDR is lit is marked stuck in `light.faultMask`, and the tracker then
holds still. All thresholds are `[PROVISIONAL]`. `HelioGrid.ino` collects
module faults into `status.faultFlags` every loop.

## Tests without hardware

Host unit tests, FW-PC link tests, a firmware-in-the-loop simulator and a PID
simulation are in `../Simulator_and_Tests`; run
`../Simulator_and_Tests/run_all_tests.ps1`. See `../TEST_PLAN.md` and
`../HARDWARE_INTEGRATION_PLAN.md`.

## Remaining TODO

- Tune all `[PROVISIONAL]` values on the hardware.
- Watchdog once worst-case loop time is measured.
- Detect INA219 power-on reset (lost calibration) if seen in tests.
- Display: retry init after repeated I2C failures.
- Optional: charger status signals, more PC commands.
- See `../REMAINING_TASKS.md` for the full list.
