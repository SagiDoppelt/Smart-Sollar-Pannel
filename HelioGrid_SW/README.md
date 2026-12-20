# HelioGrid PC software

PC-side monitor for the HelioGrid solar tracker (Arduino Uno firmware in
`../HelioGrid`). Written in C11 for Windows 10/11. It receives the
firmware's telemetry over USB serial, checks every line, keeps the latest
valid state and a 10-minute history, writes CSV logs, computes energy and
PID statistics, and shows everything on a console dashboard or an optional
raylib window. It also has a built-in simulator so it runs without an
Arduino.

The Arduino does all control. The PC only listens (and can send `PING`,
`STATUS`, `HEADER`), so the Arduino behaves the same with or without the PC.

> **Status:** compiled and tested in simulation only. Communication with the
> real Arduino has **not** been tested on hardware yet.

## Requirements

* MSYS2 with the UCRT64 GCC toolchain (already on this PC in `C:\msys64`)
* For the graphical window only: raylib (`pacman -S mingw-w64-ucrt-x86_64-raylib`,
  installed on this PC)
* The CH340 driver Windows installs for the Arduino clone

## Building

Open PowerShell in the `HelioGrid_SW` folder and put the MSYS2 tools on the
path for this window:

```powershell
$env:Path = "C:\msys64\ucrt64\bin;C:\msys64\usr\bin;" + $env:Path
```

Then:

```powershell
make
```

```powershell
make test
```

```powershell
make gui
```

**Use `make`, not `mingw32-make`.** `mingw32-make` cannot read a folder
whose path contains Hebrew letters (it stops with `readdir .: Invalid
argument`). The MSYS2 `make` in `C:\msys64\usr\bin` works. If `make` is not
available at all, `.\build.ps1`, `.\build.ps1 test` and `.\build.ps1 gui`
do the same with plain `gcc`.

In VS Code: **Terminal > Run Build Task** (Ctrl+Shift+B) builds, and the
tasks "HelioGrid: test" and "HelioGrid: run simulation" are in
**Terminal > Run Task**. Debug configurations (gdb) are in `.vscode/launch.json`.

All code compiles with `-std=c11 -Wall -Wextra -Wpedantic` without warnings.

## Running

Simulation (no Arduino needed):

```powershell
.\build\heliogrid.exe --sim
```

```powershell
.\build\heliogrid.exe --sim --speed 10
```

With the Arduino (find the port first):

```powershell
.\build\heliogrid.exe --list-ports
```

```powershell
.\build\heliogrid.exe --port COM3
```

Graphical window:

```powershell
.\build\heliogrid_gui.exe --sim --gui
```

Keys: `q` quit, `p` PING, `s` STATUS, `h` HEADER.

| Option | Meaning |
|---|---|
| `--port COMn` | serial port (default COM3) |
| `--baud N` | baud rate (default 115200) |
| `--list-ports` | list COM ports and exit |
| `--no-reconnect` | do not reopen a lost port |
| `--sim` | built-in simulator instead of the Arduino |
| `--sim-ext` | simulator sends the PROVISIONAL extended format |
| `--seed N`, `--speed X` | simulator random seed, simulated seconds per real second (1..100) |
| `--csv PATH` | CSV file (default `data/heliogrid_<date>_<time>.csv`, `_SIM` added in simulation) |
| `--no-csv` | no CSV file |
| `--baseline PATH` | fixed-panel CSV to compare against |
| `--gui` | raylib window (only in `heliogrid_gui.exe`) |
| `--quiet` | no dashboard, summary at the end only |
| `--duration S` | stop after S seconds |
| `--replay PATH` | read telemetry lines from a text file (a capture or simulator output) instead of the port; marked SIMULATED |
| `--fast` | with `--replay`: no pacing, stop at end of file |

Opening the COM port usually **resets the Uno** (DTR). The program detects
the restart, so this is harmless; it shows up as "restarts 1".

## Output files

* `data/heliogrid_<time>.csv`: one row per valid sample. Column names carry
  units (`solar_power_mW`, `battery_voltage_V`, ...). A missing measurement is
  an empty cell, not 0. `data_source` is `SIMULATED` or `DEVICE` on every row.
* `data/heliogrid_<time>_summary.csv`: energy and PID results of the session,
  written when the program exits normally (`q` or `--duration`).

### Fixed-panel vs tracked-panel comparison

1. In the firmware, keep the servos disabled (panel fixed) and record a run:
   `.\build\heliogrid.exe --port COM3 --csv data/fixed.csv`
2. Re-enable tracking and run with the baseline:
   `.\build\heliogrid.exe --port COM3 --baseline data/fixed.csv`

The dashboard then shows tracked vs fixed mean solar power and the gain in %.
The comparison is only meaningful if both runs had similar light.

## Project layout

```
HelioGrid_SW/
├── src/            C modules (see docs/architecture.md)
├── include/        headers, one per module + config.h, system_state.h
├── tests/          unit + integration tests (test_main.c runs them all)
├── data/           CSV output
├── docs/           architecture.md, protocol.md
├── build/          compiled programs
├── .vscode/        build tasks, debug and IntelliSense settings
├── Makefile, build.ps1
```

`src/platform.c` and `src/dashboard_gui.c` were added to the requested list:
the first holds the clock / sleep / console functions so that `windows.h`
stays in two small files; the second is the optional raylib window, kept
apart so the console build never needs raylib.

## Documentation

* [docs/protocol.md](docs/protocol.md): telemetry format, units, validation, provisional v2
* [docs/architecture.md](docs/architecture.md): layers, dependency diagram, buffers and ownership, error handling, metric definitions

## Tests

`make test` runs 41 test functions (398 checks; 5 functions for the
replay transport, link states, reconnect timing and dashboard data were added
in the V&V work): receive buffer, line
assembler, history buffer, protocol, parser (valid, missing, and more than 25 kinds of
invalid input), data manager (sequence, wraparound, restart, gap, link
state), CSV logger, energy analysis, PID analysis, application options and
initialisation, and integration tests that run the simulator through the
whole pipeline for 10 simulated minutes (fragmented lines, corrupted lines,
a restart, a sensor dropout, darkness, load shedding, source switching).

Replay example, using a file from the firmware-in-the-loop simulator:

```powershell
.\build\heliogrid.exe --replay ..\Simulator_and_Tests\results\sim\high_sun_telemetry.txt --speed 10
```

The whole system test suite (firmware, link, simulator, integration, PID) is
`..\Simulator_and_Tests\run_all_tests.ps1`.

## Assumptions and limitations

* Real serial communication with the Arduino is **untested**; only the
  simulator has been used.
* The firmware currently runs with `HARDWARE_ACCESS_ENABLED = false`, so its
  sensor values are its own Mock values. The dashboard shows "FIRMWARE IN
  MOCK MODE" when `hw_enabled = 0`.
* The firmware sends no sequence number and no PID output; the PC numbers
  samples itself and shows the PID output as unavailable. The extended
  `HGX` format that adds them is a provisional proposal only.
* Servo angles are commanded values; MG90S servos have no feedback, so no
  physical position, overshoot or settling is measured.
* No battery state of charge is estimated (only the firmware's voltage band).
* Energy statistics are limited to what the two INA219 sensors see, at 1
  sample per second.
* The simulator's physics (instant servos, toy battery) is only for
  exercising the software, not a model of the real system.
* Ctrl+C ends the program without the summary file (the CSV is still
  complete, because every row is flushed). Quit with `q` to get the summary.
