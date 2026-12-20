# HelioGrid PC software: architecture

## Responsibilities

The Arduino does all physical control (tracking, PID, load shedding, relay).
The PC only listens, stores, analyses and displays. The PC never sends control
commands, only `PING`, `STATUS`, `HEADER`, `HELP`, so the Arduino works the
same whether the PC is connected or not.

## Layers

| Layer | Modules | Job |
|---|---|---|
| Presentation | `dashboard.c` (console), `dashboard_gui.c` (raylib, optional) | draw the current state, history graphs and statistics |
| Application | `application.c`, `energy_analysis.c`, `pid_analysis.c`, `simulator.c`, `main.c` | lifecycle, coordination, analysis, error policy, simulated Arduino |
| Data management | `data_manager.c`, `buffer.c` (history), `logger.c` | latest valid state, timeline, history ring buffer, CSV files |
| Communication | `protocol.c`, `parser.c`, `buffer.c` (rx buffer, line assembler) | line framing, classification, parsing and validation |
| Serial interface | `serial.c`, `platform.c` | Windows COM port, clock, sleep, console keys |

Shared types live in `system_state.h` and `config.h`, which depend on nothing.

`windows.h` is included only in `serial.c` and `platform.c`. `platform.c` was
added next to the requested modules because the clock, sleep and console
keyboard are also operating-system services; putting them in `serial.c`
would give that module two jobs.

`simulator.c` is listed in the application layer: it replaces the Arduino
plus the serial port as a *byte source*, and its output enters the normal
communication layer.

## Module dependency diagram

Arrows mean "includes / calls". All arrows point down or sideways inside a
layer; there are no cycles.

```mermaid
graph TD
  main --> application
  application --> dashboard
  application --> energy_analysis
  application --> pid_analysis
  application --> simulator
  application --> data_manager
  application --> logger
  application --> parser
  application --> protocol
  application --> buffer
  application --> serial
  application --> platform
  dashboard --> energy_analysis
  dashboard --> pid_analysis
  dashboard --> data_manager
  dashboard --> protocol
  dashboard_gui -.optional.-> dashboard
  energy_analysis --> logger
  simulator --> protocol
  data_manager --> buffer
  data_manager --> parser
  data_manager --> protocol
  logger --> protocol
  parser --> protocol
  buffer --> system_state
  protocol --> system_state
  serial --> config
  system_state:::base
  classDef base fill:#eee
```

Plain-text version:

```
                      main
                        |
                   application ------------------------------+
     +---------+--------+--------+---------+---------+        |
  dashboard  energy   pid      simulator  data_manager logger  serial  platform
  (+gui)     analysis analysis    |          |    \      |
     |          |                 |        buffer  parser |
     +----------+-----------------+----------+-------+----+
                                  protocol
                                     |
                         system_state.h  config.h
```

## Data flow

```
COM port --serial_read--+
                        +--> ReceiveBuffer --> LineAssembler --> protocol_classify_line
simulator_poll ---------+                                         |
                                       "HG"/"HGX" lines --> parser_parse_telemetry
                                                                  | only if valid
                     data_manager_accept_sample (sequence, timeline, segment, flags)
                                      |            |              |
                               logger (CSV)   energy_update   pid_update
                                      \            |              /
                                       dashboard (console / raylib), 2-30 times per second
```

## Buffers, ownership and lifetime

All memory is fixed size and lives inside one `Application` struct. `main()`
allocates that struct once with `calloc` (about 100 kB, too big for the
stack) and frees it at exit. There is no other heap allocation and no global
variable (except the console screen buffer and the raylib "window open"
flag, both private to their files).

| Structure | Owner | Lifetime | Notes |
|---|---|---|---|
| `Application` | `main()` (heap) | whole run | contains everything below |
| `SerialConnection` | Application | whole run | owns a Windows `HANDLE`; `serial_close()` releases it (safe to call twice) |
| `ReceiveBuffer` (4096 B ring) | Application | whole run | full → new bytes are dropped and counted, never overwritten |
| `LineAssembler` (256 + 1 B) | Application | whole run | a finished line is valid until the next byte; too-long lines are dropped whole |
| `TelemetrySample` (parser output) | local variable in `app_process_line` | one line | written only when parsing succeeded; then copied by value |
| `HistoryBuffer` (600 samples ring) | DataManager | whole run | oldest overwritten when full; `history_get` returns a const pointer valid until the next push |
| `SystemState` | DataManager | whole run | others get `const` pointers only |
| `CsvLogger` | Application | open → close | owns a `FILE*`; each row is flushed |
| `EnergyStatistics`, `PIDStatistics`, `BaselineStats` | Application | whole run | plain values |
| `Simulator` (8 kB output buffer) | Application | whole run | |
| `DashboardView` | local in `app_run` | one frame | only const pointers into the Application |

Ring buffer logic (receive and history buffers): `head` is the next write
position, `tail` (or `head - count`) the oldest item, both wrap with
`% capacity`, and `count` separates "empty" from "full". See the comment at
the top of `buffer.h`.

## Error handling

| Problem | Reaction |
|---|---|
| bad command-line option, unreadable baseline file, explicit CSV path not creatable | message, exit code ≠ 0 |
| COM port missing / busy | shown as DISCONNECTED, retried every 2 s |
| USB cable pulled | read fails → port closed, half line dropped, retry every 2 s |
| corrupted / incomplete / out-of-range line | rejected, counted per reason, last valid state kept |
| line longer than 256 characters | dropped whole, counted |
| receive buffer full | excess bytes dropped, counted |
| no samples for 3.5 s | link shown as STALE |
| Arduino restart, `millis()` wrap, long gap | detected; new segment; no energy integrated across it |
| CSV write error (disk full, ...) | counted, shown, program continues |
| firmware header differs from expected | shown as "Header: MISMATCH" |

## Analysis definitions

Exact definitions are in the header comments of `energy_analysis.h` and
`pid_analysis.h`. Summary:

**Energy.** Trapezoidal integration of valid power between consecutive valid
samples using the real device time difference; skipped across segments and
gaps above 5 s. Average power = mean of valid samples; mean integrated power
= energy / integrated time. Energy balance = solar - load, measured between
the two INA219 sensors (includes charger and converter losses). Durations
assume the earlier sample's state held for each interval. No state of charge
is estimated.

**Fixed vs tracked.** A fixed-panel run is recorded first with the same
program (servos disabled in the firmware) and passed with `--baseline`. The
mean integrated solar power of both runs is compared. Only fair under similar
light; the software cannot check that.

**PID.** On the light-error signal only, because the servos give no position
feedback: mean error, MAE, RMSE, max |e|, time in the dead band (|e| < 3 %),
settling time (from leaving the band until an uninterrupted 3 s stay inside
it begins), servo command travel and changes per minute, and mean |PID
output| when the provisional format provides it. Resolution = 1 s
(telemetry period). Physical overshoot and physical settling are not claimed.

## Design decisions

* **Text protocol kept as the firmware has it.** The PC adapts to the real
  firmware format; extensions are only a documented provisional proposal.
* **Validity flags everywhere** instead of magic numbers for "missing".
* **Parse into a local copy, publish on success**, so bad data never
  overwrites good data.
* **Continuous timeline + segments** in one place (data manager), so the
  analysis modules do not each re-implement wrap and restart handling.
* **One gcc command per program** in the Makefile: simple, and it avoids
  shell differences between PowerShell, cmd and bash.
* **Simulator behind the byte interface**, so the whole pipeline, including
  fragmentation and corruption handling, is tested without hardware.
