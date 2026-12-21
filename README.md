# HelioGrid

Solar tracking and energy management system: Arduino Uno R3 firmware (C++)
and a Windows PC monitor (C).

| Folder | What |
|---|---|
| `HelioGrid/` | firmware sketch, see [HelioGrid/README.md](HelioGrid/README.md) |
| `HelioGrid_SW/` | PC software, see [HelioGrid_SW/README.md](HelioGrid_SW/README.md) |
| `Simulator_and_Tests/` | mocks, firmware unit tests, FW-PC link tests, simulator, PID simulation, test script |

**Status:** tested in software and simulation only. Nothing has been run on
the real hardware yet. The firmware ships with `HARDWARE_ACCESS_ENABLED =
false` (sensors simulated, no actuator driven).

## System architecture

The Arduino makes every control decision by itself. The PC receives, records,
analyses and displays data but never controls the system, so everything works
the same with or without a PC connected.

### Overview

```mermaid
flowchart TB
  subgraph IN["Sensors"]
    LDR["4 x LDR<br/>light sensors"]
    INA["2 x INA219<br/>solar + load power"]
  end

  subgraph UNO["Arduino Uno R3 firmware (C++)"]
    TRACK["Sun tracking<br/>dual-axis PID"]
    ENERGY["Energy management<br/>battery, loads, source"]
    STATE["Shared state<br/>display + telemetry"]
    TRACK --> STATE
    ENERGY --> STATE
  end

  SERVO["2 x MG90S servo<br/>pan + tilt"]
  OLED["SSD1306 OLED<br/>local display"]
  POWER["2 x MOSFET + relay<br/>loads, solar / battery source"]

  subgraph PC["Windows PC software (C)"]
    APP["Parse, validate, analyse"]
    DASH["Dashboard<br/>console / raylib GUI"]
    CSV[("CSV logs")]
    APP --> DASH
    APP --> CSV
  end

  TRACK -->|PWM| SERVO
  LDR -->|analog| TRACK
  INA -->|I2C| ENERGY
  STATE -->|I2C| OLED
  STATE <-->|"USB serial, 115200 baud"| APP
  ENERGY -->|digital| POWER
```

The arrows are signals and data, not power wiring. Pins and I2C addresses are
in [HARDWARE_INTEGRATION_PLAN.md](HARDWARE_INTEGRATION_PLAN.md).

### Firmware

A cooperative scheduler runs each module at its own rate, without `delay()`.
Modules exchange data only through one shared `SystemState`.

```mermaid
flowchart LR
  LS["LightSensors<br/>50 ms"] -->|light| DT["DualAxisTracker<br/>50 ms"]
  DT <-->|"error / step"| PID["PIDController<br/>pan, tilt"]
  DT -->|angle| SM["ServoMotor<br/>pan, tilt"]

  PS["PowerSensors<br/>200 ms"] -->|power| BM["BatteryMonitor<br/>1 s"]
  PS -->|power| EM["EnergyManager<br/>500 ms"]
  BM -->|battery level| EM
  DT --> ST[("SystemState")]
  EM --> ST
  EM -->|commands| LC["LoadControl"]
  EM -->|commands| SC["SourceControl"]
  ST --> DI["Display<br/>60 ms per line"]
  ST --> TE["Telemetry<br/>1 s"]
```

- **Tracking:** compares opposite LDR pairs and turns the difference into a
  servo step. It holds position when it is too dark or a sensor is stuck.
- **Energy:** sheds the secondary load when the battery is low and all loads
  when it is critical. Hysteresis and a minimum switching time protect the
  relay.
- **Safety interlock:** no pin is driven unless `HARDWARE_ACCESS_ENABLED` is set.

### PC software

```mermaid
flowchart LR
  COM["Serial port"] --> RX["Receive buffer<br/>+ line assembly"]
  SIM["Simulator"] --> RX
  REP["Replay file"] --> RX
  RX --> PA["Protocol + parser<br/>validation"]
  PA -->|valid samples only| DM["Data manager<br/>state + history"]
  DM --> LOG["CSV logger"]
  DM --> EA["Energy analysis"]
  DM --> PI["PID analysis"]
  DM --> UI["Dashboard<br/>console / raylib GUI"]
  EA --> UI
  PI --> UI
```

A corrupted or incomplete line is rejected and counted, and never replaces the
last valid data. More detail:
[HelioGrid_SW/docs/architecture.md](HelioGrid_SW/docs/architecture.md).

## Build

Firmware: open `HelioGrid/HelioGrid.ino` in the Arduino IDE, board
**Arduino Uno**, Upload. Serial Monitor 115200 baud, Newline.

PC software (MSYS2 UCRT64 gcc), from **PowerShell** in `HelioGrid_SW`:

```powershell
make
```

or, without make:

```powershell
.\build.ps1
```

Use MSYS2 `make`, not `mingw32-make`, and do not start it from Git Bash
(gcc loses `TMP` there).

## Run

```powershell
.\HelioGrid_SW\build\heliogrid.exe --list-ports
```

```powershell
.\HelioGrid_SW\build\heliogrid.exe --port COM3
```

```powershell
.\HelioGrid_SW\build\heliogrid.exe --sim --speed 10
```

## Tests

Everything (firmware compile for the Uno, PC tests, firmware unit tests,
link tests, simulator, integration, end-to-end replay, PID simulation):

```powershell
powershell -ExecutionPolicy Bypass -File .\Simulator_and_Tests\run_all_tests.ps1
```

The log goes to `Simulator_and_Tests\results\test_log.txt`. It finds the
Arduino IDE (Microsoft Store) by itself; set `HG_ARDUINO_TOOLCHAIN` to an
Arduino folder to override.

## Simulator

The simulator runs the real firmware `setup()`/`loop()` against a physical
model. After `run_all_tests.ps1` has built it:

```powershell
.\Simulator_and_Tests\build\fw_sim.exe --list
```

```powershell
.\Simulator_and_Tests\build\fw_sim.exe --scenario high_sun
```

Watch a scenario in the PC software:

```powershell
.\HelioGrid_SW\build\heliogrid.exe --replay .\Simulator_and_Tests\results\sim\high_sun_telemetry.txt --speed 10
```

Simulation results are **not** hardware results and the PID numbers are not a
calibration.

## Documents

- [COMMUNICATION_PROTOCOL.md](COMMUNICATION_PROTOCOL.md): FW-PC contract
- [TEST_PLAN.md](TEST_PLAN.md), [TEST_RESULTS.md](TEST_RESULTS.md)
- [HARDWARE_INTEGRATION_PLAN.md](HARDWARE_INTEGRATION_PLAN.md): pinout, bring-up, risks
- [REMAINING_TASKS.md](REMAINING_TASKS.md), [CHANGELOG.md](CHANGELOG.md)
