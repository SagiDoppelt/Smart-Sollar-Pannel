# HelioGrid remaining tasks

Ordered by what to do next. "HW" = needs the physical hardware.

## A. Before connecting any hardware (software only)

1. Review the changes in this V&V round (`git log`, `CHANGELOG.md`) and
   decide whether to keep them.
2. Decide on the PID structure (finding F-6): keep Ki = 0, or freeze/reset
   the integral while the error is inside the dead band. Re-run
   `Simulator_and_Tests/pid_sim` after any change.
3. Optional protocol hardening (F-5): add a sequence number and a checksum
   (the `HGX` v2 proposal). Needs a coordinated FW + SW change and a version
   bump; the link tests (LINK-*) must be updated together.
4. Optional: fix the 4 `-Wuseless-cast` warnings (FW, host strict build) and
   the SW `-Wconversion`/`-Wdouble-promotion` notes. Cosmetic.
5. Optional: OLED text truncation for extreme values (F-9).

## B. Hardware bring-up (HW), in this order

Follow `HARDWARE_INTEGRATION_PLAN.md` section 8.

1. USB link with the default (Mock) firmware: header at boot, 1 line/s,
   PING/STATUS/HEADER/FAULTS. Capture with `--csv`, replay with `--replay`.
2. I2C scan: 0x40, 0x41 (A0 strap), 0x3C.
3. LDRs: divider orientation (more light = higher), real values in light and
   dark, then set `TRACK_MIN_TOTAL_LIGHT` and the `LDR_FAULT_*` thresholds.
4. INA219 x2: calibration and shunt value against a multimeter.
5. OLED.
6. Servos on a separate supply: limits, direction flags, pulse range, current.
7. Tracker: tune Kp, dead band, max step; measure the real pointing error.
8. MOSFET and relay polarity with dummy loads.
9. Battery thresholds with a lab supply, then the real cell behind a
   protected charger.
10. Measure loop time and free RAM; then add a watchdog.
11. Outdoor tracked vs fixed comparison (`--baseline`).

## C. Things that cannot be checked without hardware

Battery charging safety, power path, source switching, servo currents and
supply drops, real power balance, sensor accuracy, real loop timing and free
RAM, real UART behaviour (CH340, DTR reset). No software test in this
repository covers them.

## D. Open firmware TODOs (from the firmware README)

- Watchdog once worst-case loop time is measured.
- Detect INA219 power-on reset (lost calibration) if seen in tests.
- Display: retry init after repeated I2C failures.
- Optional: charger status signals, more PC commands.
