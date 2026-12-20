# HelioGrid test results (no-hardware phase)

Run: 2026-12-20, Windows 11, `Simulator_and_Tests/run_all_tests.ps1`.
Full output of that run: `Simulator_and_Tests/results/test_log.txt`.
Every PASS below comes from a program that ran; nothing was marked from
reading code. **No hardware test was run** (nothing was connected).

## Summary

| Step | Level | Result |
|---|---|---|
| 1 FW compile for Arduino Uno (avr-gcc, `-warnings all`) | L0 | PASS, 0 warnings |
| 1b Test-only override refused in an Uno build | L0 | PASS (`#error`) |
| 2 FW strict host warnings (`-Wconversion -Wsign-conversion -Wold-style-cast -Wshadow ...`) | L0 | INFO: 4 warnings, all `-Wuseless-cast` (casts that matter on the 16-bit AVR) |
| 2 SW strict warnings (`-Wconversion -Wshadow -Wformat=2 ...`) | L0 | INFO: 1 float conversion (parser.c:94, intended), 8 `-Wdouble-promotion` (printf), 0 with the project flags |
| 2 SW `gcc -fanalyzer` | L0 | PASS, 0 findings |
| 3 SW unit + integration tests | L1/L3 | PASS, 41 functions, 398 checks, 0 failed |
| 4 FW unit tests | L1 | PASS, 16 cases, 514 checks, 0 failed |
| 5 FW-SW link tests | L2 | PASS, 8 cases, 44 checks, 0 failed |
| 6 System simulator with real FW loop | L3 | PASS, 15/15 scenarios |
| 7 SW integration on simulator output | L3 | PASS, 15/15 scenarios |
| 8 End-to-end `heliogrid.exe --replay` | L3 | PASS (exit 0, 68 CSV rows, summary written) |
| 9 PID simulation | L3 | PASS (hard checks); metrics below are simulation only |
| Hardware tests | L4 | **NOT RUN, blocked: no hardware** |

## L0 Compilation and memory (measured)

| Item | Before this work | After |
|---|---|---|
| Flash (program) | 16,642 B (51 %) | 17,538 B (54 %) of 32,256 |
| SRAM (globals) | 826 B (40 %) | 918 B (44 %) of 2,048 |
| Free for stack | 1,222 B | 1,130 B |
| Compiler warnings (`-warnings all`) | 0 | 0 |
| `malloc`/`new`/`delay` in the linked image | none | none (checked with `avr-nm`) |

Stack estimate (`-fstack-usage`, separate build without LTO): largest frames
`Display::formatLine` 60 B, `Display::update` 28 B, `DualAxisTracker::update`
27 B, `PIDController::compute` 25 B. Deepest chain loop -> Display -> snprintf
is estimated well under 300 B, leaving a large margin in the 1,130 B. This
is an estimate; the real free RAM must be measured on the Uno.

The +92 B SRAM are the new LDR filter (4 x 4 sample ring buffers, sums,
filtered values, stuck counters) and the mock values of PowerSensors.

Blocking calls (code review, not measured): no `delay()`. `Serial.print` of
a 117-char telemetry line overflows the 64-byte TX buffer, so `loop()` waits
about (117 - 64) / 11.5 = 4.6 ms once per second. The OLED writes one line
per call (comment in Display.h: about 4 ms at 400 kHz). Both are far below
the 50 ms tracking period, but must be measured on the hardware.

## L1 Firmware unit tests (actual output)

| ID | Subject | Checks | Result |
|---|---|---|---|
| FW-01 | read 4 LDR values (HW/Mock/Disabled) | 14 | PASS |
| FW-02 | moving average, circular buffer | 17 | PASS |
| FW-03 | horizontal/vertical error | 24 | PASS |
| FW-04 | darkness detection | 9 | PASS |
| FW-05 | PID P/I/D/full | 17 | PASS |
| FW-06 | anti-windup, output limit | 207 | PASS |
| FW-07 | dead band, no jitter | 8 | PASS |
| FW-08 | servo angle limits | 14 | PASS |
| FW-09 | millis() timing and wrap | 13 | PASS |
| FW-10 | INA219 readings (fake chip) | 27 | PASS |
| FW-11 | battery state machine | 25 | PASS |
| FW-12 | load shedding, hysteresis, pins | 39 | PASS |
| FW-13 | source switching | 20 | PASS |
| FW-14 | sensor failures | 29 | PASS |
| FW-15 | UART messages and commands | 45 | PASS (failed before the header fix) |
| FW-16 | fast state transitions | 6 | PASS |

Measured by FW-15: worst-case telemetry line = 117 characters.

## L1 Software unit tests

All 41 test functions pass (398 checks). New in this work:
`test_replay_options`, `test_replay_fast_whole_file`,
`test_replay_paced_link_states` (ONLINE -> STALE -> ONLINE -> DISCONNECTED),
`test_reconnect_timing` (retry every 2 s, never counted as reconnect while
failing, `--no-reconnect` honoured), `test_dashboard_mock_data` (values,
`n/a` for missing data, Mock-mode warning).

## L2 FW-SW link tests

| ID | Result | Notes |
|---|---|---|
| LINK-01 constants | PASS | 115200 baud, 1000 ms, 3 %, 4 LDRs |
| LINK-02 boot header | PASS | failed before the header fix |
| LINK-03 default / extreme | PASS | |
| LINK-04 20,000 random states | PASS | all values identical |
| LINK-05 replies / commands | PASS | |
| LINK-06 byte stream into PC app | PASS | CRLF, 1 byte at a time, 2.25 mWh |
| LINK-07 truncated lines | PASS | every prefix rejected |
| LINK-08 corruption | PASS | 4,809 corrupted lines, 272 accepted (268 digit->digit) |

## L3 System simulator (real firmware `setup()`/`loop()`)

| Scenario | Result | Measured |
|---|---|---|
| high_sun | PASS | mean power >= 97 % of maximum |
| low_sun | PASS | |
| move_horizontal | PASS | settling 1.80 s (40 deg step, to 3.5 deg) |
| move_vertical | PASS | settling 1.80 s |
| move_both | PASS | |
| ldr_noise | PASS | |
| sudden_shade | PASS | |
| darkness | PASS | |
| battery_cycle | PASS | |
| low_battery | PASS | |
| source_switching | PASS | relay changes never < 10 s apart |
| load_switching | PASS | |
| sensor_failure | PASS | fault bits raised and cleared |
| comm_loss | PASS | 8 lines dropped |
| bad_telemetry | PASS | 11 corrupted, 1 restart, 2 headers |

## L3 Software integration

15/15 scenarios: accepted samples equal good lines, rejects equal corrupted
lines, restarts and gaps detected, CSV rows equal samples. Energy example
(high_sun): PC 49.38 mWh vs simulator truth 49.93 mWh (1.1 %, the PC starts
at the first sample 1 s in). With gaps (comm_loss) the PC integrates only
what it saw: 20.83 of 25.00 mWh, as designed.

## L3 PID simulation (SIMULATION ONLY, plant model, not a calibration)

30 deg step, model dead band 2.25 deg:

| Gains | Rise s | Settle s | Overshoot % | Steady err deg | Cmd changes/min |
|---|---|---|---|---|---|
| P 0.02 | 4.36 | 4.72 | 0 | 2.0 | 0 |
| **P 0.05 (current)** | 1.40 | 1.63 | 0 | 2.0 | 0 |
| P 0.10 | 0.72 | 0.87 | 0 | 1.0 | 0 |
| P 0.30 | 0.61 | 1.06 | 9.5 | 0.0 | 0 |
| PI 0.05 / 0.02 | 0.86 | 12.16 | 20.0 | 2.0 | 51 |
| PI 0.05 / 0.20 | 0.62 | never | 39.9 | 1.4 | 150 |
| PID 0.05 / 0.02 / 0.002 | 0.98 | 10.51 | 19.9 | 2.0 | 56 |
| PID 0.05 / 0.02 / 0.010 | 1.21 | 13.86 | 16.7 | 1.7 | 86 |

Noise (fixed sun, RMS pointing error / changes per min): P 0.05: 2.00 / 0
(no noise), 1.01 / 0 (10 counts), 0.81 / 1.1 (25 counts). PI 0.05/0.20:
1.6-1.9 deg and 76-131 changes/min. Angle limit (sun at 190 deg for 20 s):
commands stop at 170; recovery to the new sun position 1.4-2.2 s, no
windup penalty seen. Sweep -10..190 deg: commands always within 10..170.
CSV files: `Simulator_and_Tests/results/pid/`.

## Engineering findings

| # | Finding | Severity | Status |
|---|---|---|---|
| F-1 | **Boot header never sent**: `Telemetry::begin()` called `sendHeader()` before setting `initialized`, so the guard skipped it. The PC's own `HEADER` request is usually lost in the Uno bootloader after the DTR reset. | bug, FW-SW | **fixed** (Telemetry.cpp), FW-15/LINK-02 |
| F-2 | With no battery reading the relay goes to rest, but telemetry/OLED could still show `SOLAR`. | bug (wrong report) | **fixed** (EnergyManager.cpp), FW-13 |
| F-3 | No LDR filtering (open TODO). | missing requirement | **added** 4-sample moving average |
| F-4 | Fault flags undefined; a broken LDR was not detected. | missing requirement | **added** `FaultBit`, stuck-LDR detection, `FAULTS` command |
| F-5 | No checksum: 5.6 % of single-character corruptions pass (digit->digit). | protocol limit | documented; proposal in COMMUNICATION_PROTOCOL.md |
| F-6 | The PID output is an **angle step**, so the loop already integrates; adding Ki causes overshoot and hunting (51-150 command changes/min), because the integral term keeps moving the servo while the error sits inside the dead band. | design | documented; recommendation: keep Ki = 0 or freeze/reset the integral inside the dead band |
| F-7 | Steady pointing error = dead band in degrees (2.25 deg in the model) + 0.5 deg from integer commands. The conversion % -> degrees depends on the real LDR head. | design | documented; calibrate on hardware |
| F-8 | Anti-windup acts on the PID output limit, not on the servo angle limit. | low | simulated: no recovery penalty; note |
| F-9 | OLED lines can be cut for extreme values (`-Wformat-truncation`). `snprintf` keeps it safe. | cosmetic | note |
| F-10 | `Serial.print` blocks ~4.6 ms per telemetry line. | timing | acceptable; measure on HW |
| F-11 | Battery voltage is read under load (load INA219), so it sags when loads switch on. 100 mV hysteresis is the only protection against load on/off cycling. | HW risk | verify with real battery |
| F-12 | Moderate LDR noise lowers the steady error (dither past the dead band). | model insight | simulation only |
| F-13 | MSYS2 `make` started from Git Bash loses `TMP` (gcc "cannot create temporary file"). | tooling | Makefile note; script uses gcc directly |

## Blocked (need hardware)

Real UART over CH340, DTR reset timing, ADC/LDR values and divider
orientation, servo direction and limits, INA219 addresses/calibration/
accuracy, OLED, MOSFET/relay polarity, power path and charging safety, servo
current, real power balance, loop timing and free RAM on the Uno, PID tuning.
See HARDWARE_INTEGRATION_PLAN.md.
