# HelioGrid communication protocol (as implemented)

This is the protocol **as both programs implement it today**, checked by
compiling the firmware's `Telemetry.cpp` and the PC's `protocol.c` /
`parser.c` into one test program (`Simulator_and_Tests/fw_sw_link`, LINK-01..08).
Hardware communication over a real cable has **not** been tested yet.

Sources of truth: firmware `HelioGrid/Telemetry.cpp`, `HelioGrid/Config.h`;
PC `HelioGrid_SW/src/protocol.c`, `parser.c`, `include/config.h`.
`HelioGrid_SW/docs/protocol.md` has the PC-side detail (validation, v2 proposal).

## 1. Physical link

| Item | Firmware | PC | Match |
|---|---|---|---|
| Interface | Uno USB (UART0, D0/D1) | Windows COM port (CH340 driver) | - |
| Baud | `Config::UART_BAUD_RATE = 115200` | `HG_DEFAULT_BAUD = 115200` | yes (LINK-01) |
| Frame | 8N1 (Arduino default) | 8N1, no flow control | yes |
| Line end | `Serial.println` = **`\r\n`** | accepts `\n` and `\r\n` | yes (LINK-06) |
| Max line | worst case **117 chars** (FW-15) | 256 chars | yes |
| Rate | `INTERVAL_TELEMETRY_MS = 1000` | `HG_FW_TELEMETRY_INTERVAL_MS = 1000` | yes (LINK-01) |

Opening the COM port pulses DTR and resets most Uno boards. The firmware then
prints its boot lines again; the PC detects the restart from `uptime_ms`.

## 2. Firmware to PC lines

| Line starts with | Meaning |
|---|---|
| `# HelioGrid started` | boot message (once per reset) |
| `#HG,` | header with the 23 field names (at boot and on `HEADER`) |
| `HG,` | telemetry, 24 comma-separated tokens |
| `#FAULTS,<n>` | answer to `FAULTS` (new) |
| `# commands: ...` | answer to `HELP` |
| `PONG` | answer to `PING` |
| `ERR unknown command`, `ERR line too long` | command errors |

Every non-telemetry reply starts with `#`, `PONG` or `ERR`, so the PC never
mistakes it for data (LINK-05).

**Fixed in this work:** the boot header was never sent. `Telemetry::begin()`
called `sendHeader()` before marking the module initialised, and
`sendHeader()` returns at once when the module is not active. The PC asked
for `HEADER` after opening the port, but that request usually arrives while
the Uno is still in its bootloader after the DTR reset, and is lost. Found by
FW-15 and LINK-02, fixed in `Telemetry.cpp`.

## 3. Telemetry line (`HG,`), field by field

`NA` = measurement missing (never sent as 0). Types are the firmware types
before printing; the PC parses them into the C types shown.

| # | Name | FW source (type) | Unit / values | PC field (type) | Range checked by PC |
|---|---|---|---|---|---|
| 0 | `HG` | literal | prefix | - | - |
| 1 | `uptime_ms` | `status.uptimeMs` (uint32) | ms since reset, wraps at 2^32 | `device_uptime_ms` (uint32) | 0..4294967295 |
| 2-5 | `ldr0..3` | `light.raw[]` (uint16) | ADC counts; 0 TL, 1 TR, 2 BL, 3 BR | `ldr[]` (uint16) | 0..1023, all 4 or none |
| 6 | `pan_err_pct` | `tracking.panError` (int16) | %, + = more light RIGHT | `horizontal.pid.error_pct` (float) | -100..100 |
| 7 | `tilt_err_pct` | `tracking.tiltError` (int16) | %, + = more light TOP | `vertical.pid.error_pct` (float) | -100..100, with 6 |
| 8 | `pan_cmd_deg` | `panCommand.angleDeg` (uint8) | degrees, **commanded** | `horizontal.command_deg` (float) | 0..180 |
| 9 | `tilt_cmd_deg` | `tiltCommand.angleDeg` (uint8) | degrees, **commanded** | `vertical.command_deg` (float) | 0..180 |
| 10 | `servos_on` | `actuatorsEnabled` | 0/1 | `servos_enabled` (bool) | 0/1 |
| 11-13 | `solar_mV,mA,mW` | `power.solar` (int32 x3) | mV, mA (0.1 mA truncated), mW (2 mW steps) | `solar` (V, mA, mW floats) | 0..40000 mV, +-32768 mA, 0..200000 mW |
| 14-16 | `load_mV,mA,mW` | `power.load` (int32 x3) | same | `load` | same |
| 17 | `bat_mV` | `battery.voltage_mV` (int32) | mV (= load INA219 bus voltage) | `battery_V` (float, V) | 0..40000 mV |
| 18 | `bat_level` | `battery.level` | `CRIT` `LOW` `NORM` `FULL` `NA` | `battery_level` (enum) | word list |
| 19 | `crit_load` | `criticalLoadCommand` | `ON`/`OFF`, **command** | `critical_load` | word list |
| 20 | `sec_load` | `secondaryLoadCommand` | `ON`/`OFF`, **command** | `secondary_load` | word list |
| 21 | `source` | `sourceCommand` | `SOLAR` (relay switched) / `BATT` (rest), **command** | `source` | word list |
| 22 | `cmd_valid` | `energy.commandsValid` | 0/1 | `commands_valid` | 0/1 |
| 23 | `hw_enabled` | `hardwareAccessEnabled` | 0/1; 0 = sensor values are the firmware's Mock values | `hw_enabled` | 0/1 |

Units: the firmware sends mV, the PC stores volts (`voltage_V = mV / 1000`),
everything else keeps its unit. LINK-04 checks 20,000 random firmware states:
every value arrives identical (voltages to 1 mV).

Notes:
* `pan_err_pct` / `tilt_err_pct` are computed from the **filtered** LDR values
  (4-sample moving average, new), while `ldr0..3` are the latest raw samples.
* Errors inside the dead band (|e| < 3 %) are sent as 0.
* Errors are `NA` when the light data is missing, too dark (sum < 200), or an
  LDR looks stuck (new). LDR values are still sent in the stuck case, so the
  PC can see the bad channel (e.g. `ldr0 = 0`).
* Load and source fields are **commands**. When `cmd_valid = 0` the firmware
  applies the safe state (loads OFF, relay at rest). **Fixed in this work:** in
  that case the firmware now also *reports* `BATT`; before, it could report
  `SOLAR` while the relay was really at rest (FW-13).
* The power register of the INA219 is unsigned: `mW` is a magnitude even when
  the current is negative.

### System states visible in telemetry

| Condition | How it appears |
|---|---|
| Firmware in Mock mode (default) | `hw_enabled = 0`; PC shows "FIRMWARE IN MOCK MODE" |
| Dark | `pan_err_pct = tilt_err_pct = NA`, angles unchanged |
| LDR stuck | errors `NA`, one `ldrN` at 0; `FAULTS` bit 0 |
| Solar / load sensor missing | its three fields `NA`; `FAULTS` bit 1 / 2 |
| Battery unknown | `bat_mV = NA`, `bat_level = NA`, `cmd_valid = 0`, loads `OFF`, source `BATT` |
| Load shedding | `bat_level = LOW` -> `sec_load = OFF`; `CRIT` -> both `OFF` |
| Source | `SOLAR` / `BATT`; at most one change per 10 s |
| Firmware restart | `uptime_ms` drops, boot comment + header again |

## 4. PC to firmware commands

Text line, ends with `\n` (a `\r` is ignored). Firmware buffer: 23 characters.

| Command | Reply | Sent by PC |
|---|---|---|
| `PING` | `PONG` | key `p` |
| `STATUS` | one telemetry line now | key `s` |
| `HEADER` | the `#HG,` header | after opening the port, key `h` |
| `FAULTS` | `#FAULTS,<decimal>` (new) | not yet (no key) |
| `HELP` | `# commands: PING STATUS HEADER FAULTS HELP` | - |
| other | `ERR unknown command` | - |
| > 23 chars | `ERR line too long` (rest of the line dropped) | - |

`FAULTS` bits (`FaultBit` in `SystemState.h`): 1 = LDR stuck, 2 = solar
INA219, 4 = load INA219, 8 = battery voltage unknown, 16 = OLED write failed.
The flags are rebuilt every loop, so a bit clears when the problem is gone.

## 5. Bad and partial messages

| Case | Firmware | PC |
|---|---|---|
| Line cut (no newline) | - | kept until `\n`; dropped on disconnect (LINK-07, INT bad_telemetry) |
| Several lines in one read | - | all processed (SW tests, LINK-06) |
| Truncated line | - | rejected: field count (LINK-07: every prefix rejected) |
| Noise byte | - | rejected: number / character check |
| Extra field | - | rejected: field count |
| Overlong line | command > 23 chars -> `ERR line too long` | > 256 chars dropped |
| Digit changed into another digit | - | **cannot be detected** (no checksum) |

LINK-08 measured this: of 4,809 lines with one corrupted character, 272
were accepted, 268 of them digit-to-digit changes. A checksum (for example
`*XX` at the end of the line, in the provisional `HGX` format) would close
this gap; it needs a coordinated change on both sides.

## 6. Status

| Check | Result |
|---|---|
| Baud, interval, dead band, LDR count | match |
| Field order, count, names (header) | match (header now sent at boot) |
| Types and ranges | every firmware value is inside the PC range |
| Units | match (mV -> V on the PC) |
| Separators and line end | match (`,` and `\r\n`) |
| States, servo angles, loads, source | match; source report fixed |
| Bad / partial messages | rejected, except undetectable digit changes |
| Real cable, CH340, DTR reset | **not tested (needs hardware)** |
