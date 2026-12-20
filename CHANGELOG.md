# Changelog

## V&V round, no hardware (December 2026)

Before this round the folder was not a git repository. A repository was
created and the original state committed as the baseline (`d0ce28b`), so
every change below can be seen with `git diff d0ce28b`. No existing file was
deleted.

### Firmware (`HelioGrid/`, C++)

- **Fixed: boot header never sent** (Telemetry.cpp). `initialized` is now set
  before `sendHeader()`. Found by FW-15 / LINK-02. (F-1)
- **Fixed: relay at rest reported as SOLAR** when the battery reading is
  invalid (EnergyManager.cpp). Now publishes `Rest` and `commandsValid = 0`. (F-2)
- **Added: LDR moving average** (`LDR_FILTER_WINDOW = 4`, PROVISIONAL);
  `LightState.filtered`; tracker uses the filtered values. (F-3)
- **Added: stuck-LDR detection** (`LDR_FAULT_*`, PROVISIONAL) and
  `LightState.faultMask`; tracker holds and resets the PIDs on a fault. (F-4)
- **Added: fault flags** `FaultBit` in SystemState.h, filled every loop by
  `computeFaultFlags()` in HelioGrid.ino; new `FAULTS` command. (F-4)
- Added `PowerSensors::setMockReading`, `solarPresent()`, `loadPresent()`;
  mock power is now a magnitude.
- Added `Display::lastWriteOk()`.
- Config.h: test-only flag `HG_TEST_ONLY_FORCE_HARDWARE_ACCESS` for PC unit
  tests; it is an `#error` in an Arduino build. `HARDWARE_ACCESS_ENABLED`
  stays `false` for the Uno.
- Memory: Flash 16,642 -> 17,538 B, SRAM 826 -> 918 B, 0 warnings.

### PC software (`HelioGrid_SW/`, C)

- Added `--replay PATH` and `--fast`: read telemetry from a text file
  (capture or simulator output) through the normal parser and data manager.
  Replay data is marked SIMULATED.
- Added `tests/test_transport.c` (5 functions): replay, link states,
  reconnect timing, dashboard data. 36 -> 41 functions, 354 -> 398 checks.
- Makefile / build.ps1 include the new test file; Makefile notes on
  mingw32-make and the Git Bash TMP problem.
- README and docs/protocol.md updated.

### New: `Simulator_and_Tests/`

- `mocks/`: Arduino, Serial, Wire (fake INA219 + OLED), Servo mocks; tiny
  test framework.
- `fw_unit_tests/`: 16 firmware unit test cases (514 checks).
- `fw_sw_link/`: 8 FW-to-PC link test cases (real Telemetry.cpp into the real
  PC parser).
- `fw_sim/`: firmware-in-the-loop simulator (real `setup()`/`loop()`), plant
  model, 15 scenarios, transport faults.
- `sw_integration/check_replay.c`: PC software checked against every scenario.
- `pid_sim/`: PID simulation with CSV output (simulation only).
- `run_all_tests.ps1`: compiles the firmware for the Uno and runs everything.

### New documents

COMMUNICATION_PROTOCOL.md, TEST_PLAN.md, TEST_RESULTS.md,
HARDWARE_INTEGRATION_PLAN.md, REMAINING_TASKS.md, CHANGELOG.md, README.md.
