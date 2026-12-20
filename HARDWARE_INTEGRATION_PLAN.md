# HelioGrid hardware integration plan

Everything in this file is a **plan**. None of it has been checked on
hardware. Software tests and simulations passing says **nothing** about
whether the circuit is safe or correct.

No wiring diagram or written pin requirement was found in the project
folder, so the table below is the mapping **in the code** (`Config.h`, all
marked `[VERIFY]`). Compare it with your schematic before powering anything.

## 1. Pinout (from Config.h)

| Arduino pin | Signal | Direction | Module / note |
|---|---|---|---|
| A0 | LDR 0, top-left | analog in | LightSensors |
| A1 | LDR 1, top-right | analog in | LightSensors |
| A2 | LDR 2, bottom-left | analog in | LightSensors |
| A3 | LDR 3, bottom-right | analog in | LightSensors |
| A4 | I2C SDA | bidirectional | INA219 x2, OLED (fixed by the ATmega328P) |
| A5 | I2C SCL | out | same |
| D9 | pan servo signal | PWM (Servo lib, Timer1) | ServoMotor |
| D10 | tilt servo signal | PWM (Servo lib, Timer1) | ServoMotor |
| D5 | critical load MOSFET gate | digital out, HIGH = ON (assumed) | LoadControl |
| D6 | secondary load MOSFET gate | digital out, HIGH = ON (assumed) | LoadControl |
| D7 | source relay driver | digital out, HIGH = energised (assumed) | SourceControl |
| D0/D1 | USB serial | UART | Telemetry (do not use for anything else) |

Notes: the Servo library uses Timer1, so `analogWrite()` on D9/D10 is not
available (not used). D5/D6 are only switched on/off. Free pins: D2-D4,
D8, D11-D13.

## 2. I2C addresses (7-bit)

| Device | Address in code | How to set | Check |
|---|---|---|---|
| INA219 solar | 0x40 | A0, A1 straps open | I2C scan |
| INA219 load | 0x41 | **A0 strap closed** on that board | I2C scan |
| SSD1306 OLED | 0x3C | some boards are 0x3D | I2C scan |

Pull-ups: most breakout boards have 10 kOhm pull-ups each; three boards in
parallel give about 3.3 kOhm, fine for 400 kHz. Check that none pulls up to
a voltage above 5 V.

## 3. Libraries and tools

| Item | Version | Use |
|---|---|---|
| Arduino IDE | 1.8.57 (Microsoft Store) | build/upload; `arduino-builder` used by the test script |
| AVR core | bundled (avr-gcc 7.3) | Uno |
| `Servo` | bundled | servos |
| `Wire` | bundled | I2C |
| INA219, SSD1306 | **own drivers** in PowerSensors.cpp / Display.cpp | no external library |
| PC software | MSYS2 UCRT64 gcc, raylib 5.5 (optional GUI) | HelioGrid_SW |

## 4. Initialisation order (setup())

1. Telemetry (`Serial.begin(115200)`, boot text, header).
2. LoadControl and SourceControl: OFF / rest level written **before** the pins
   become outputs, then `forceAllOff` / `forceRest`.
3. LightSensors.
4. Servos (begin only), then DualAxisTracker: PID setup, home 90 deg, attach
   (attach only in Hardware mode).
5. PowerSensors (`Wire.begin`, 400 kHz, 3 ms I2C timeout, INA219 config +
   calibration).
6. BatteryMonitor, EnergyManager.
7. Display (SSD1306 init, clear).
8. Scheduler start.

Hardware risk in this order: servos are attached in step 4 and jump to 90 deg
at once. Make sure the head can move freely before the first power-up.

## 5. First check for each component (one at a time)

Enable with `HARDWARE_ACCESS_ENABLED = true` and **one** module set to
`ModuleMode::Hardware`; keep the rest Mock/Disabled.

| Component | Test | Expected / pass |
|---|---|---|
| Uno + USB | upload default sketch, PC: `heliogrid.exe --port COMx` | `header OK`, 1 line/s, "FIRMWARE IN MOCK MODE" |
| I2C bus | I2C scanner sketch | 0x40, 0x41, 0x3C found |
| LDRs | Hardware mode LightSensors, cover each LDR in turn | the matching `ldrN` drops; more light = **higher** value (else see 7) |
| INA219 solar | lab supply + resistor, compare with a multimeter | V within 1 %, I within a few % |
| INA219 load | same | same; current sign correct |
| OLED | Display Hardware | 8 text lines |
| Servos (no head attached) | separate 5 V supply, Servo Hardware | move to 90 deg; check 10..170 do not hit a stop |
| Tracker | lamp moved left/right | head follows; else flip `PAN_DIRECTION`/`TILT_DIRECTION` |
| MOSFETs | LED + resistor as load first | `ON` lights the LED; else `MOSFET_ACTIVE_HIGH` |
| Relay | no load first, listen / LED | `SOLAR` energises; many modules are active LOW -> `RELAY_ACTIVE_HIGH = false` |
| Battery band | adjustable supply in place of the cell (no charger connected) | CRIT < 3.2 V, LOW < 3.4 V, FULL >= 4.05/4.15 V |
| `FAULTS` command | type `FAULTS` in the serial monitor, unplug a sensor | bit set, clears after reconnect |

## 6. Parameters that need real calibration

All in `Config.h`, marked `[PROVISIONAL]` or `[VERIFY]`:

* Tracking: `PID_*_KP/KI/KD`, `TRACK_MAX_STEP_DEG`, `TRACK_DEADBAND_PCT`
  (decides the resting error in degrees, finding F-7), `TRACK_MIN_TOTAL_LIGHT`,
  `PAN_DIRECTION`, `TILT_DIRECTION`. Keep Ki = 0 unless the integral is frozen
  in the dead band (finding F-6).
* LDR: `LDR_FILTER_WINDOW`, `LDR_FAULT_*` thresholds, divider orientation.
* Servos: `SERVO_*_MIN/MAX_DEG`, `SERVO_MIN/MAX_PULSE_US`, `SERVO_HOME_DEG`.
* INA219: `INA219_CALIBRATION` and the shunt value (0.1 Ohm assumed),
  `INA219_CONFIG_VALUE`.
* Battery: `BATTERY_*_MV`, `BATTERY_HYSTERESIS_MV` (voltage under load!).
* Source: `SOLAR_SURPLUS_ON/OFF_MW`, `SOURCE_MIN_SWITCH_MS`.
* Polarity: `MOSFET_ACTIVE_HIGH`, `RELAY_ACTIVE_HIGH`.
* Timing: task intervals; then add a watchdog after measuring loop time.
* `OLED_HEIGHT` (64 or 32).

## 7. Hardware risks to check

| Risk | Why | What to do |
|---|---|---|
| Servo current | MG90S can draw several hundred mA each, more at stall; the Uno 5 V pin/USB cannot supply that | separate 5 V supply, common GND, bulk capacitor near the servos |
| Brown-out / reset | servo start-up current dips the 5 V rail | measure 5 V with a scope during moves |
| Li-ion charging safety | 18650 cells can overheat/ignite if over-charged, over-discharged or shorted | use a dedicated charger with protection (e.g. TP4056 + DW01 type board); the firmware does **not** control charging |
| Power path | relay changeover can drop or short sources | check break-before-make, add diodes as the design needs |
| Relay coil | inductive kick | transistor driver + flyback diode; never drive the coil from a pin directly |
| MOSFET | must be fully on at 5 V gate | logic-level part, gate resistor, pull-down so it is OFF during reset |
| INA219 limits | bus voltage max 26 V; shunt rating | panel open-circuit voltage well below 26 V |
| ADC reference | AVcc moves with the 5 V rail | LDR readings change with servo load; check |
| LDR divider orientation | the tracker assumes more light = higher reading | measure; flip the fault check (Config) if needed |
| Mechanical limits | servo forced against a stop draws stall current | set the limits by hand before attaching |
| Pins during reset | outputs float until `setup()` | pull-downs on MOSFET gates and relay driver |

## 8. Gradual integration plan

1. **USB only**: default firmware + PC software; confirm the link (header,
   1 line/s, PING/STATUS/FAULTS). Record a capture with `--csv` and replay it
   with `--replay` to compare with the simulator.
2. **Sensors, no actuators**: LDRs, then each INA219, then the OLED, each in
   Hardware mode alone. Calibrate against a multimeter.
3. **Tracker without power stage**: servos on their own supply, head without
   panel, then with panel. Set direction flags and limits. Tune Kp first
   (Ki = 0), log with the PC and compare with `results/pid`.
4. **Loads with dummy loads** (LEDs/resistors), battery replaced by a lab
   supply: sweep the voltage through the thresholds, check shedding.
5. **Relay without sources**, then with a lab supply as "solar".
6. **Real battery** behind a protected charger, short supervised runs, then
   longer runs. Measure the real power balance.
7. **Outdoor run**: tracked vs fixed comparison (`--baseline`).

After each step: run `run_all_tests.ps1` again if code changed, and note the
real values found in `Config.h`.

## 9. Cannot be verified without hardware

* Battery charging safety, power path and source switching behaviour.
* Servo currents, supply drops, brown-out resets.
* Real power balance and energy figures.
* Sensor accuracy (LDR response, INA219 calibration, shunt tolerance).
* Real LDR head geometry, so the dead band in degrees and the PID behaviour.
* Real loop timing, I2C timing, free RAM at run time.
* Real UART behaviour (CH340 driver, DTR reset, buffer timing).
