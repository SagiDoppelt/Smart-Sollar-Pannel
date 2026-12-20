/**
 * @file    pid_analysis.c
 * @brief   PID tracking metrics. Definitions are in pid_analysis.h.
 */
#include "pid_analysis.h"

#include <math.h>
#include <string.h>

#include "config.h"

void pid_init(PIDStatistics *ps)
{
    memset(ps, 0, sizeof(*ps));
    ps->deadband_pct = HG_FW_DEADBAND_PCT;
}

/** Settling state machine for one new error sample at time t. */
static void settle_step(PIDAxisStatistics *a, bool inside, uint64_t t)
{
    switch (a->phase) {
    case HG_SETTLE_UNKNOWN:
        /* Wait for the first "inside" sample as a reference; a large error
         * at start-up is not counted, because its start time is unknown. */
        if (inside) {
            a->phase = HG_SETTLE_SETTLED;
        }
        break;
    case HG_SETTLE_SETTLED:
        if (!inside) {
            a->phase = HG_SETTLE_DISTURBED;
            a->disturbance_start_ms = t;
            a->disturbances++;
        }
        break;
    case HG_SETTLE_DISTURBED:
        if (inside) {
            a->phase = HG_SETTLE_CONFIRMING;
            a->inside_since_ms = t;
        }
        break;
    case HG_SETTLE_CONFIRMING:
        if (!inside) {
            a->phase = HG_SETTLE_DISTURBED;  /* left again: keep the start */
        } else if (t - a->inside_since_ms >= HG_SETTLE_HOLD_MS) {
            const double settle = (double)(a->inside_since_ms - a->disturbance_start_ms);
            a->settle_events++;
            a->settle_sum_ms += settle;
            a->settle_last_ms = settle;
            if (settle > a->settle_max_ms) {
                a->settle_max_ms = settle;
            }
            a->phase = HG_SETTLE_SETTLED;
        }
        break;
    }
}

static void axis_update(PIDAxisStatistics *a, const AxisMeasurement *m,
                        const TelemetrySample *s, double deadband)
{
    /* --- error statistics --- */
    if (m->pid.error_valid) {
        const double e = m->pid.error_pct;
        const double abs_e = fabs(e);
        const bool inside = abs_e < deadband;

        a->samples++;
        a->sum_error     += e;
        a->sum_abs_error += abs_e;
        a->sum_sq_error  += e * e;
        if (abs_e > a->max_abs_error) {
            a->max_abs_error = abs_e;
        }

        if (a->have_prev_error && s->dt_valid && s->segment == a->prev_error_segment) {
            a->observed_ms += s->dt_ms;
            if (a->prev_inside) {
                a->deadzone_ms += s->dt_ms;
            }
        } else if (a->have_prev_error && s->segment != a->prev_error_segment) {
            a->phase = HG_SETTLE_UNKNOWN;  /* restart / gap: start over */
        }
        settle_step(a, inside, s->timeline_ms);

        a->have_prev_error    = true;
        a->prev_inside        = inside;
        a->prev_error_segment = s->segment;
    } else {
        /* Error unknown (e.g. too dark): we cannot follow settling. */
        a->have_prev_error = false;
        a->phase = HG_SETTLE_UNKNOWN;
    }

    /* --- servo command activity --- */
    if (m->command_valid) {
        if (a->have_prev_command && s->segment == a->prev_command_segment) {
            const double change = fabs((double)m->command_deg - (double)a->prev_command_deg);
            if (change >= 0.5) {  /* the firmware sends whole degrees */
                a->command_travel_deg += change;
                a->command_changes++;
            }
        }
        a->have_prev_command    = true;
        a->prev_command_deg     = m->command_deg;
        a->prev_command_segment = s->segment;
    }

    /* --- PID output, when the provisional format carries it --- */
    if (m->pid.output_valid) {
        a->output_samples++;
        a->sum_abs_output += fabs((double)m->pid.output_deg);
    }
}

void pid_update(PIDStatistics *ps, const TelemetrySample *s)
{
    axis_update(&ps->horizontal, &s->horizontal, s, ps->deadband_pct);
    axis_update(&ps->vertical, &s->vertical, s, ps->deadband_pct);
}

double pid_mean_error(const PIDAxisStatistics *a)
{
    return a->samples ? a->sum_error / (double)a->samples : 0.0;
}

double pid_mae(const PIDAxisStatistics *a)
{
    return a->samples ? a->sum_abs_error / (double)a->samples : 0.0;
}

double pid_rmse(const PIDAxisStatistics *a)
{
    return a->samples ? sqrt(a->sum_sq_error / (double)a->samples) : 0.0;
}

double pid_deadzone_fraction(const PIDAxisStatistics *a)
{
    return a->observed_ms ? (double)a->deadzone_ms / (double)a->observed_ms : 0.0;
}

double pid_changes_per_minute(const PIDAxisStatistics *a)
{
    return a->observed_ms
               ? (double)a->command_changes / ((double)a->observed_ms / 60000.0)
               : 0.0;
}

double pid_mean_settle_ms(const PIDAxisStatistics *a)
{
    return a->settle_events ? a->settle_sum_ms / (double)a->settle_events : 0.0;
}

double pid_mean_abs_output(const PIDAxisStatistics *a)
{
    return a->output_samples ? a->sum_abs_output / (double)a->output_samples : 0.0;
}
