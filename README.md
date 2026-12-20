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
