# HelioGrid test plan (no-hardware phase)

Goal: verify as much of the firmware (FW), the PC software (SW) and the link
between them as possible **without hardware**, and prepare the hardware phase.
Results are in [TEST_RESULTS.md](TEST_RESULTS.md). One command runs everything:

```powershell
powershell -ExecutionPolicy Bypass -File .\Simulator_and_Tests\run_all_tests.ps1
```

## Test levels (kept separate)

| Level | What runs | Where | Hardware? |
|---|---|---|---|
| L0 Build / static | FW compiled for the Uno with the IDE's avr-gcc; SW with gcc; strict warnings; memory | `run_all_tests.ps1` steps 1-3 | no |
| L1 FW unit | real FW classes, hardware calls replaced by mocks | `Simulator_and_Tests/fw_unit_tests` | no |
| L1 SW unit | SW modules | `HelioGrid_SW/tests` | no |
| L2 FW-SW link | real FW `Telemetry.cpp` output into real SW parser/pipeline | `Simulator_and_Tests/fw_sw_link` | no |
| L3 Simulation | real FW `setup()`/`loop()` + plant model, 15 scenarios | `Simulator_and_Tests/fw_sim` | no |
| L3 SW integration | simulator output through the whole SW pipeline, CLI end-to-end | `Simulator_and_Tests/sw_integration` | no |
| L3 PID simulation | real tracker/PID classes + servo/LDR model | `Simulator_and_Tests/pid_sim` | no |
| L4 Hardware | component bring-up, calibration, power path | [HARDWARE_INTEGRATION_PLAN.md](HARDWARE_INTEGRATION_PLAN.md) | **yes, not run** |

A test passes only when its program ran and all its checks held. Nothing is
marked PASS from reading code.

## How the firmware runs on the PC

`Simulator_and_Tests/mocks` provides `Arduino.h`, `Wire.h`, `Servo.h` and
`avr/pgmspace.h` replacements. The FW `.cpp` files compile unchanged with g++.
`millis()`, `analogRead()`, `digitalWrite()`, `Serial`, the I2C bus (with a
fake INA219 register file and a fake SSD1306) and the servo are software.

* Unit tests build with `HG_TEST_ONLY_FORCE_HARDWARE_ACCESS`, so the
  Hardware-mode code (analogRead, INA219 driver, pins, servo attach) can run
  against the mocks. `Config.h` stops an Arduino build that defines it
  (`#error`), and step 1b of the script checks that.
* The system simulator builds **without** that flag: it runs the production
  configuration (sensors Mock, actuators Disabled) and injects sensor values
  through the firmware's own mock hooks.

Limit: the PC has 32-bit `int`, the AVR 16-bit. The arithmetic was reviewed for
16-bit `int` by hand, but the PC tests cannot prove AVR integer behaviour; the
Uno build (step 1) is the only AVR-specific check.

## L1 Firmware unit tests (input -> expected output)

| ID | Input | Expected |
|---|---|---|
| FW-01 | 4 LDR values via analogRead A0-A3 (HW), injected (Mock), Disabled | values in channel order, clamp 0..1023, invalid when disabled |
| FW-02 | sample sequences: fill, overflow, 1000 wraps, step, +-40 noise, 1023s | 4-sample moving average, rounded, no drift, no 16-bit overflow |
| FW-03 | quadrant patterns incl. one LDR at 1023 | pan/tilt % with correct sign, -100..100, filtered values used |
| FW-04 | total light 199/200/0, invalid data | dark below 200: error invalid, servo command held |
| FW-05 | P, I, D, PID with known gains and dt; negative gains; dt 0 | textbook output; bad config refused |
| FW-06 | saturating error 10 s, reversal, huge input | output clamped to +-2 deg; leaves saturation < 2 s |
| FW-07 | errors 2 %/3 %, +-2 % noise for 10 s | dead band: 2 % -> 0, 3 % kept; servo command never changes |
| FW-08 | angles 0/255, tracker pushed both ways, attach | clamp 10..170; max 2 deg/update; attach only in HW |
| FW-09 | PeriodicTask at/before interval, late call, 2^32 wrap; tracker dt over wrap | due exactly at interval; wrap-safe |
| FW-10 | fake INA219 registers (normal, max, negative, OVF), mock injection | correct mV/mA/mW; OVF invalid; config/calibration written |
| FW-11 | battery voltages around every threshold, both directions | bands with +100 mV hysteresis on the way up |
| FW-12 | discharge/recharge sequence; load pins in HW | secondary shed at LOW, all at CRIT, hysteresis; pins follow polarity; invalid -> OFF |
| FW-13 | solar surplus sequence, sensor loss, battery unknown | >500 / <100 mW, 10 s lock-out, immediate fallback; source Rest when undecided |
| FW-14 | INA219 absent/appears/lost; LDR stuck; OLED missing/unplugged | invalid (never stale); re-probe; loads OFF; fault after 1 s, clears; no crash |
| FW-15 | telemetry of empty/full/extreme state; commands incl. long, split, empty | boot header; 24 fields; NA; CRLF; < 256 chars; correct replies |
| FW-16 | fast oscillation: battery, solar surplus, light validity, sun side | no chatter: hysteresis, relay lock-out, bounded steps |

## L1 Software unit tests

Existing suite (`HelioGrid_SW/tests`, 36 functions) plus `test_transport.c`
(5 new functions). Coverage of the requested list:

| # | Requirement | Tests |
|---|---|---|
| 1 | UART message parser | test_parse_valid_v1, _missing, _rejects_bad_input (25+ cases) |
| 2 | Circular buffers | test_rx_fifo_order, _wraparound, test_history_order_and_overwrite |
| 3 | Message assembly buffer | test_assembler_basic_and_crlf |
| 4 | Partial messages | test_assembler_multiple_and_fragmented, test_pipeline_fragmented (1 byte at a time) |
| 5 | Several messages per read | test_pipeline_fragmented_and_multiple |
| 6 | Wrong / too long messages | test_parse_rejects_bad_input, test_assembler_too_long |
| 7 | Buffer overflow | test_rx_overflow_is_safe, dashboard tiny buffer |
| 8 | System state management | test_dm_sequence_and_timeline, _restart_wrap_gap, _link_and_counters |
| 9 | CSV files | test_logger_create_append_refuse, _summary_and_default_path |
| 10 | Average / max power | test_energy_constant_power_one_hour, test_energy_baseline_comparison |
| 11 | Energy with real sample times | test_energy_trapezoid_uses_real_dt, _skips_gaps_restarts_missing |
| 12 | PID data analysis | test_pid_error_metrics, _settling_time, _command_activity |
| 13 | Disconnect / reconnect | test_app_init_and_errors, **test_reconnect_timing**, **test_replay_paced_link_states** (ONLINE -> STALE -> ONLINE -> DISCONNECTED) |
| 14 | Dashboard from mock data | test_integration_full_scenario, **test_dashboard_mock_data** |
| - | Replay transport | **test_replay_options**, **test_replay_fast_whole_file** |

## L2 FW-SW link tests

| ID | Input | Expected |
|---|---|---|
| LINK-01 | Config.h vs config.h | baud, interval, dead band, LDR count equal |
| LINK-02 | FW boot output | comment + header; PC header check passes |
| LINK-03 | power-on state; extreme full state | parse OK, values identical |
| LINK-04 | 20,000 random FW states | every line parses; every value identical |
| LINK-05 | all FW replies; all PC commands | classified correctly; no command unknown to the FW |
| LINK-06 | FW bytes (CRLF) fed 1 byte at a time to the PC app | 10 samples, 0 rejects, header OK, Mock flag, 2.25 mWh |
| LINK-07 | every truncated prefix of a FW line | all rejected |
| LINK-08 | 5,000 lines with one corrupted character | most rejected; undetectable ones counted and reported |

## L3 System simulator scenarios

Plant model assumptions are listed in `fw_sim.cpp` (LDR head 1.33 %/deg,
servo 300 deg/s, toy 40 mWh battery, 1.5 W panel). Every run is deterministic.

| Scenario | Stimulus | Pass criteria |
|---|---|---|
| high_sun | full sun moving 0.05 deg/s | within 3.5 deg >= 95 %; power >= 97 % |
| low_sun | 30 % sun | still tracks, not "dark" |
| move_horizontal / move_vertical | 40 deg step | settles < 6 s; other axis still |
| move_both | sun circling ~4 deg/s | max error < 8 deg; within 3.5 deg >= 70 % |
| ldr_noise | sigma 15 counts | < 40 command changes/min; error < 4 deg |
| sudden_shade | cloud to 12 %; one-sided shadow | deflects on shadow, returns after |
| darkness | 30 s night | errors NA, commands frozen, re-acquire |
| battery_cycle | charge, night, charge | FULL and LOW reached; loads match band |
| low_battery | no sun | LOW then CRIT; shedding order kept |
| source_switching | sun square wave 3 s | several switches, never < 10 s apart |
| load_switching | battery around LOW | shed happens, no chatter |
| sensor_failure | solar INA219 dead 20 s, LDR0 broken 15 s | fault bits set and cleared; errors NA |
| comm_loss | 8 s output dropped | ~8 lines lost (PC sees a gap) |
| bad_telemetry | every 7th line corrupted + FW restart | corruptions injected; 2 headers |

The simulator's 30-60 s scenarios cover the plant's dynamic range; the
"aligned" tolerance is 3.5 deg because the firmware dead band (3 %) equals
2.25 deg in this model plus 0.5 deg command rounding (see TEST_RESULTS.md,
finding F-7). A first run with 2 deg failed for that reason.

## L3 Software integration (per scenario)

Accepted samples = good lines sent; rejects = corrupted lines sent; header
matches; restarts detected; gap detected after comm loss; link DISCONNECTED
at the end; Mock flag; SIMULATED label; CSV rows = samples; PC solar energy
within 3 % + 0.83 mWh of the simulator's 1 ms truth (clean scenarios) or
below it (scenarios with gaps); dashboard text builds. Plus one end-to-end
run of `heliogrid.exe --replay ... --fast --quiet --csv` (exit 0, CSV and
summary file written).

## L3 PID simulation

Step 30 deg for P (Kp 0.02/0.05/0.10/0.30), PI, PID; noise 0/10/25 counts;
sun beyond the 170 deg limit for 20 s (anti-windup at the angle limit); sun
sweeping -10..190 deg (limits). Metrics: rise, settling, overshoot,
steady-state error, RMS error, command changes per minute, recovery time.
Hard checks: commands stay within 10..170 deg in every run; default gains
settle < 5 s with steady error <= dead band. **Results are simulation only.**

## L4 Hardware (not run)

See [HARDWARE_INTEGRATION_PLAN.md](HARDWARE_INTEGRATION_PLAN.md).
