/**
 * @file    pid_analysis.h
 * @brief   Application Layer: performance of the two tracking PIDs.
 *
 * IMPORTANT LIMITS. The servos have no position feedback, and the PC only
 * receives one sample per second. The "error" is the LIGHT imbalance
 * between LDR halves (in %), not an angle. Therefore:
 *   - no physical overshoot and no physical position settling time is
 *     claimed; every metric below is about the light-error signal;
 *   - time resolution of settling / dead-zone metrics = telemetry period.
 *
 * Metric definitions, per axis, over valid error samples e_i (in %):
 *   mean error         = sum(e_i) / N              (bias, sign kept)
 *   MAE                = sum(|e_i|) / N
 *   RMSE               = sqrt(sum(e_i^2) / N)
 *   max |error|        = max(|e_i|)
 *   inside dead zone   = |e| < HG_FW_DEADBAND_PCT (the firmware already
 *                        forces such errors to 0)
 *   dead-zone time     = sum of intervals whose EARLIER sample was inside
 *   dead-zone fraction = dead-zone time / observed time
 *   disturbance        = the error leaves the dead zone after being settled
 *   settling time      = from the first sample outside the dead zone to the
 *                        first sample of an uninterrupted stay inside it
 *                        that lasts at least HG_SETTLE_HOLD_MS
 *   command activity   = total |change| of the commanded angle between
 *                        consecutive samples (deg), number of changes, and
 *                        changes per minute of observed time
 *   mean |PID output|  = only when the provisional HGX format provides it
 */
#ifndef HG_PID_ANALYSIS_H
#define HG_PID_ANALYSIS_H

#include <stdbool.h>
#include <stdint.h>

#include "system_state.h"

typedef enum {
    HG_SETTLE_UNKNOWN = 0,  /* start / after a restart: no reference yet */
    HG_SETTLE_SETTLED,      /* error inside the dead zone                */
    HG_SETTLE_DISTURBED,    /* error outside the dead zone               */
    HG_SETTLE_CONFIRMING    /* back inside, waiting for the hold time    */
} HgSettlePhase;

typedef struct {
    /* error statistics */
    uint32_t samples;
    double   sum_error;
    double   sum_abs_error;
    double   sum_sq_error;
    double   max_abs_error;
    uint64_t observed_ms;
    uint64_t deadzone_ms;

    /* settling */
    HgSettlePhase phase;
    uint64_t disturbance_start_ms;
    uint64_t inside_since_ms;
    uint32_t disturbances;
    uint32_t settle_events;
    double   settle_sum_ms;
    double   settle_max_ms;
    double   settle_last_ms;

    /* servo command activity */
    double   command_travel_deg;
    uint32_t command_changes;

    /* PID output (provisional format only) */
    uint32_t output_samples;
    double   sum_abs_output;

    /* previous sample */
    bool     have_prev_error;
    bool     prev_inside;
    uint32_t prev_error_segment;
    bool     have_prev_command;
    float    prev_command_deg;
    uint32_t prev_command_segment;
} PIDAxisStatistics;

typedef struct {
    PIDAxisStatistics horizontal;
    PIDAxisStatistics vertical;
    double            deadband_pct;
} PIDStatistics;

void pid_init(PIDStatistics *ps);
void pid_update(PIDStatistics *ps, const TelemetrySample *sample);

double pid_mean_error(const PIDAxisStatistics *a);
double pid_mae(const PIDAxisStatistics *a);
double pid_rmse(const PIDAxisStatistics *a);
double pid_deadzone_fraction(const PIDAxisStatistics *a);   /* 0..1        */
double pid_changes_per_minute(const PIDAxisStatistics *a);
double pid_mean_settle_ms(const PIDAxisStatistics *a);      /* 0 if none   */
double pid_mean_abs_output(const PIDAxisStatistics *a);     /* 0 if none   */

#endif /* HG_PID_ANALYSIS_H */
