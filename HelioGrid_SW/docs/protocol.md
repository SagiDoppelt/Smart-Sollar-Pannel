# HelioGrid telemetry protocol

> The verified, up-to-date contract (with test references) is
> [../../COMMUNICATION_PROTOCOL.md](../../COMMUNICATION_PROTOCOL.md).

This is the contract between the Arduino firmware (`HelioGrid/Telemetry.cpp`)
and the PC software (`protocol.c`, `parser.c`). It was written by reading the
firmware source; **real hardware communication has not been tested yet**.

## Physical link

| Item | Value |
|---|---|
| Interface | Arduino Uno USB, CH340 USB-UART, Windows virtual COM port |
| Settings | 115200 baud, 8 data bits, no parity, 1 stop bit, no flow control |
| Encoding | printable ASCII, one message per line |
| Line end | `\n` (the PC also accepts `\r\n`) |
| Max line | 256 characters (longer lines are dropped as a whole) |
| Rate | one telemetry line per second (`INTERVAL_TELEMETRY_MS = 1000`) |

Raw C structures are never sent. Text is independent of compiler padding and
byte order, can be read in any serial monitor, and each line can be checked
on its own.

## Line types (firmware to PC)

| Starts with | Meaning | Example |
|---|---|---|
| `HG,` | telemetry, protocol version 1 (**current firmware format**) | `HG,12345,500,...` |
| `#HG,` | header: names of the telemetry fields | `#HG,uptime_ms,ldr0,...` |
| `#` | comment / start-up message | `# HelioGrid started` |
| `PONG` | answer to `PING` | |
| `ERR` | the firmware did not understand a command | `ERR unknown command` |
| `HGX,` | telemetry, version 2, **PROVISIONAL**, not sent by the firmware yet | `HGX,2,77,12345,...` |

The firmware prints `# HelioGrid started` and the header after every reset,
which the PC uses to check that both sides agree on the field list.

## Commands (PC to firmware)

`PING` → `PONG`, `STATUS` → one telemetry line now, `HEADER` → the header
line, `FAULTS` → `#FAULTS,<n>` (fault bit mask, a `#` comment line for the
PC), `HELP` → list of commands. Each command ends with `\n`. The PC sends
`HEADER` after opening the port.

## Version 1 telemetry line (current firmware)

24 comma separated tokens:

| # | Name | Unit / values | PC field | Missing allowed |
|---|---|---|---|---|
| 0 | `HG` | prefix | | |
| 1 | `uptime_ms` | ms, Arduino `millis()`, 0..4294967295 | `device_uptime_ms` | no |
| 2-5 | `ldr0..ldr3` | ADC counts 0..1023: top-left, top-right, bottom-left, bottom-right | `ldr[]` | all four together |
| 6 | `pan_err_pct` | % of total light, -100..100 | `horizontal.pid.error_pct` | together with 7 |
| 7 | `tilt_err_pct` | %, -100..100 | `vertical.pid.error_pct` | together with 6 |
| 8 | `pan_cmd_deg` | degrees 0..180, **commanded**, not measured | `horizontal.command_deg` | yes |
| 9 | `tilt_cmd_deg` | degrees 0..180, **commanded** | `vertical.command_deg` | yes |
| 10 | `servos_on` | 0/1 | `servos_enabled` | no |
| 11-13 | `solar_mV, solar_mA, solar_mW` | solar INA219 (mV is converted to V on the PC) | `solar` | all three together |
| 14-16 | `load_mV, load_mA, load_mW` | load INA219 | `load` | all three together |
| 17 | `bat_mV` | mV (firmware takes it from the load INA219 bus voltage) | `battery_V` | yes |
| 18 | `bat_level` | `CRIT` `LOW` `NORM` `FULL` `NA` (a voltage band, **not** state of charge) | `battery_level` | `NA` |
| 19 | `crit_load` | `ON` / `OFF`, **command** | `critical_load` | |
| 20 | `sec_load` | `ON` / `OFF`, **command** | `secondary_load` | |
| 21 | `source` | `SOLAR` (relay switched) / `BATT` (relay at rest), **command** | `source` | |
| 22 | `cmd_valid` | 0/1: the energy manager made a real decision | `commands_valid` | no |
| 23 | `hw_enabled` | 0/1: firmware hardware interlock. **0 means all sensor values are the firmware's own Mock values** | `hw_enabled` | no |

A missing measurement is the text `NA`, never `0`. On the PC every
measurement has a validity flag, so a real 0 mW and "no reading" stay
different. Notes:

* The firmware already sets errors with |e| < 3 % (dead band) to 0.
* The firmware does not send a sequence number. The PC numbers the samples
  itself (`sequence`), and detects lost lines from `uptime_ms` jumps.
* The firmware does not send the PID output. On the PC it is "unavailable".
* Load and source fields are what the firmware *commanded*. Whether a load
  really runs can only be seen in the load INA219 power.

### Example

```
HG,12345,500,510,490,505,4,-3,92,88,1,6000,150,900,3700,100,370,3700,NORM,ON,OFF,SOLAR,1,0
```

Solar 6.000 V, 150 mA, 900 mW; battery 3.700 V, band NORM; critical load ON,
secondary OFF; relay commanded to SOLAR; firmware in Mock mode (`hw_enabled=0`).

## Version 2 line: PROVISIONAL, not coordinated with the firmware

The firmware does **not** send this. It is a proposal that adds what version 1
lacks. The PC parser and simulator support it (`--sim-ext`) so the format can
be tried before deciding whether to change the firmware.

```
HGX,2,<seq>,<the 23 data fields of version 1>,<pan_pid_out>,<tilt_pid_out>,<fault_flags>
```

29 tokens. Extra fields:

| Field | Meaning |
|---|---|
| `2` | protocol version. Any other value is rejected |
| `seq` | firmware sequence number, 0..4294967295 (shows lost lines directly) |
| `pan_pid_out`, `tilt_pid_out` | PID output = angle step per tracking update, degrees, decimal, or `NA` |
| `fault_flags` | 0..65535 or `NA`. Bit meanings are **not defined yet** (the firmware has a TODO) |

## Validation done by the PC

A line is rejected, and the last good state is kept, when any of these fails:

1. length at most 256, only printable ASCII
2. known prefix (`HG` / `HGX`) and version (`2` for HGX)
3. exact token count (24 / 29), no empty token
4. every number fully numeric (no `+5`, ` 5`, `5x`), no overflow, inside its
   range (LDR 0..1023, error -100..100, angle 0..180, flags 0/1, voltages
   0..40000 mV, currents ±32768 mA, power 0..200000 mW)
5. every word one of the known values
6. groups consistent: 4 LDRs, the two PID errors, and the three values of each
   INA219 channel are all present or all `NA`

Rejected lines are counted per reason and shown on the dashboard.

## Time and restarts

`uptime_ms` wraps after about 49.7 days and restarts at 0 after a reset (also
caused by opening the COM port, which pulses DTR on many Uno boards). The PC
tells the two apart and builds a continuous `timeline_ms`; after a restart or
a gap longer than 5 s it starts a new `segment`, and energy is never
integrated across segments. See `data_manager.c`.
