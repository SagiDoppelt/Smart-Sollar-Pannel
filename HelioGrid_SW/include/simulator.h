/**
 * @file    simulator.h
 * @brief   A software stand-in for the Arduino, for running without hardware.
 *
 * The simulator behaves like the firmware on the other end of the cable:
 * it produces the SAME text lines (protocol_format_sample), at the same
 * rate, and answers PING / STATUS / HEADER / HELP. The application feeds
 * its output bytes into exactly the same receive buffer -> line assembler
 * -> parser path as real serial bytes. Only the byte source differs.
 *
 * What it simulates (one 600 s scenario, repeated):
 *   - the sun moving slowly; LDR readings computed from the panel's
 *     pointing error; PID tracking with the firmware's gains, limits,
 *     dead band and 50 ms update period -> PID convergence
 *   - solar power depending on irradiance and pointing error
 *   - sudden partial and full shading (a passing cloud edge)
 *   - a dim period and evening: battery drains, load shedding, power
 *     source transitions with the firmware's 10 s relay lock-out
 *   - a solar INA219 dropout ("NA" values) and darkness (PID error "NA")
 *   - one Arduino restart (uptime back to 0, start-up text, header)
 *   - transport faults: lines split into random fragments, several lines
 *     in one chunk, and about 1 line in 25 deliberately corrupted
 *
 * Simplifications (simulation only): the servo reaches the commanded angle
 * instantly; the battery is a toy linear model with a tiny capacity so that
 * its thresholds are crossed within minutes. None of this is used for real
 * data. Every simulated sample is flagged SIMULATED by the application.
 *
 * Ownership: plain struct owned by the caller (the Application); no heap.
 */
#ifndef HG_SIMULATOR_H
#define HG_SIMULATOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "system_state.h"

#define HG_SIM_OUT_CAPACITY 8192u
#define HG_SIM_CMD_MAX      32u

typedef struct {
    /* configuration */
    uint32_t rng_state;
    bool     extended;        /* send provisional "HGX" lines instead of "HG" */
    double   speed;           /* simulated seconds per real second            */

    /* clocks */
    bool     started;
    uint64_t last_real_ms;
    double   sim_ms;          /* simulated time since the start              */
    double   uptime_ms;       /* simulated Arduino millis() (reset on restart)*/
    double   next_tracking_ms;
    double   next_telemetry_ms;
    bool     restart_done;

    /* plant + firmware model */
    double   pan_deg, tilt_deg;        /* commanded angles (float, as fw) */
    double   pan_out_deg, tilt_out_deg;/* last PID outputs                */
    double   battery_charge;           /* 0..1 toy model                  */
    HgBatteryLevel battery_level;
    HgPowerSource  source;
    double   last_switch_uptime_ms;
    bool     has_switched;
    uint32_t sequence;
    TelemetrySample current;           /* latest simulated "firmware" state */

    /* outgoing bytes (what the "Arduino" has sent but the PC not yet read) */
    char     out[HG_SIM_OUT_CAPACITY];
    size_t   out_len;
    size_t   out_pos;

    /* incoming command line (PC -> simulated Arduino) */
    char     cmd[HG_SIM_CMD_MAX];
    size_t   cmd_len;

    /* statistics, for tests and the dashboard */
    uint32_t lines_sent;
    uint32_t corrupted_sent;
    uint32_t restarts;
    uint32_t chunks;
} Simulator;

void simulator_init(Simulator *sim, uint32_t seed, bool extended, double speed);

/** Advances the simulation to real time now_ms and returns the next chunk
 *  of "received" bytes (a random-length piece of the pending text).
 *  @return number of bytes copied into out (may be 0). */
size_t simulator_poll(Simulator *sim, uint64_t now_ms, uint8_t *out,
                      size_t capacity);

/** Bytes the PC "sends" to the simulated Arduino (commands). */
void simulator_write(Simulator *sim, const uint8_t *data, size_t length);

/** Simulated seconds since start (for the dashboard). */
double simulator_time_s(const Simulator *sim);

#endif /* HG_SIMULATOR_H */
