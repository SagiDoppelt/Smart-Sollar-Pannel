/**
 * @file    dashboard.c
 * @brief   Console dashboard (always built) + stubs for the raylib window
 *          when it is not compiled in.
 *
 * Drawing method: the whole screen is first written into one text buffer,
 * then printed with a single fputs(). Moving the cursor to the top-left
 * ("\x1b[H") and overwriting, instead of clearing the screen, avoids the
 * flicker a "cls" would cause.
 */
#include "dashboard.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "data_manager.h"
#include "parser.h"
#include "protocol.h"

#define DASH_BUFFER_SIZE 16384u
#define CHART_ROWS       4

/* ANSI colour codes */
#define C_RESET  "\x1b[0m"
#define C_BOLD   "\x1b[1m"
#define C_DIM    "\x1b[2m"
#define C_RED    "\x1b[31m"
#define C_GREEN  "\x1b[32m"
#define C_YELLOW "\x1b[33m"
#define C_CYAN   "\x1b[36m"
#define C_MAG    "\x1b[35m"

/* ------------------------------------------------------------------------ */
/* Text buffer writer (bounded, like the one in protocol.c)                  */
/* ------------------------------------------------------------------------ */
typedef struct {
    char  *out;
    size_t capacity;
    size_t length;
    bool   colour;
} Screen;

static void put(Screen *s, const char *format, ...)
{
    va_list args;
    int     n;
    size_t  room;

    if (s->length + 1u >= s->capacity) {
        return;  /* full: silently stop, the buffer stays a valid string */
    }
    room = s->capacity - s->length;
    va_start(args, format);
    n = vsnprintf(s->out + s->length, room, format, args);
    va_end(args);
    if (n < 0) {
        return;
    }
    s->length += ((size_t)n < room) ? (size_t)n : room - 1u;
}

/** Colour code, only when colours are enabled. */
static const char *col(const Screen *s, const char *code)
{
    return s->colour ? code : "";
}

/** Ends a line: clears what an earlier, longer frame left there. */
static void endl(Screen *s)
{
    put(s, "%s\n", s->colour ? "\x1b[K" : "");
}

static void format_duration(char *out, size_t size, uint64_t ms)
{
    const uint64_t total_s = ms / 1000u;
    const unsigned h = (unsigned)(total_s / 3600u);
    const unsigned m = (unsigned)((total_s / 60u) % 60u);
    const unsigned sec = (unsigned)(total_s % 60u);
    if (h > 0u) {
        snprintf(out, size, "%uh%02um%02us", h, m, sec);
    } else {
        snprintf(out, size, "%um%02us", m, sec);
    }
}

/* ------------------------------------------------------------------------ */
/* Charts                                                                    */
/* ------------------------------------------------------------------------ */
typedef enum { SERIES_SOLAR, SERIES_LOAD, SERIES_H_ERR, SERIES_V_ERR } Series;

static bool series_value(const TelemetrySample *s, Series which, double *v)
{
    switch (which) {
    case SERIES_SOLAR: *v = s->solar.power_mW; return s->solar.valid;
    case SERIES_LOAD:  *v = s->load.power_mW;  return s->load.valid;
    case SERIES_H_ERR: *v = s->horizontal.pid.error_pct; return s->horizontal.pid.error_valid;
    case SERIES_V_ERR: *v = s->vertical.pid.error_pct;   return s->vertical.pid.error_valid;
    }
    return false;
}

/** Draws a small bar chart of the last HG_GRAPH_POINTS samples.
 *  Bars grow from 0 towards the value, so signed data (PID errors) grows
 *  up and down from a middle zero line. '?' marks a missing value. */
static void chart(Screen *scr, const HistoryBuffer *h, Series which,
                  const char *title, const char *unit, bool symmetric)
{
    double values[HG_GRAPH_POINTS];
    bool   valid[HG_GRAPH_POINTS];
    size_t n = history_count(h);
    size_t first = n > HG_GRAPH_POINTS ? n - HG_GRAPH_POINTS : 0u;
    size_t count = n - first;
    size_t i;
    int    row;
    double lo = 0.0, hi = 1.0, peak = 0.0;

    for (i = 0; i < count; ++i) {
        const TelemetrySample *s = history_get(h, first + i);
        valid[i] = (s != NULL) && series_value(s, which, &values[i]);
        if (valid[i] && fabs(values[i]) > peak) {
            peak = fabs(values[i]);
        }
    }
    /* Auto-scale with a sensible minimum so noise is not blown up. */
    if (symmetric) {
        hi = peak > 10.0 ? peak : 10.0;
        lo = -hi;
    } else {
        hi = peak > 100.0 ? peak : 100.0;
        lo = 0.0;
    }

    put(scr, " %s%-18s%s %s+%.0f %s", col(scr, C_BOLD), title, col(scr, C_RESET),
        col(scr, C_DIM), hi, unit);
    put(scr, "%s", col(scr, C_RESET));
    endl(scr);

    for (row = 0; row < CHART_ROWS; ++row) {
        /* This text row covers values from row_lo to row_hi. */
        const double row_hi = hi - (hi - lo) * (double)row / CHART_ROWS;
        const double row_lo = hi - (hi - lo) * (double)(row + 1) / CHART_ROWS;
        put(scr, "   |");
        for (i = 0; i < HG_GRAPH_POINTS; ++i) {
            char c = ' ';
            if (i < count) {
                if (!valid[i]) {
                    c = (row == CHART_ROWS - 1) ? '?' : ' ';
                } else {
                    const double v = values[i];
                    const double bar_lo = v < 0.0 ? v : 0.0;
                    const double bar_hi = v < 0.0 ? 0.0 : v;
                    if (bar_hi > row_lo && bar_lo < row_hi) {
                        c = '#';
                    } else if (symmetric && row_lo < 0.0 && row_hi >= 0.0) {
                        c = '-';  /* zero line */
                    }
                }
            }
            put(scr, "%c", c);
        }
        put(scr, "|");
        endl(scr);
    }
}

/* ------------------------------------------------------------------------ */
/* Main formatter                                                            */
/* ------------------------------------------------------------------------ */
static void power_row(Screen *scr, const char *name, const PowerMeasurement *m,
                      const PowerChannelStats *st, bool have)
{
    put(scr, "   %-7s", name);
    if (have && m->valid) {
        put(scr, "%6.2f V %8.1f mA %8.1f mW", m->voltage_V, m->current_mA, m->power_mW);
    } else {
        put(scr, "%s     n/a (measurement missing)  %s", col(scr, C_YELLOW), col(scr, C_RESET));
    }
    put(scr, "  avg %7.1f  max %7.1f  E %9.3f mWh",
        energy_avg_power_mW(st), st->max_mW, st->energy_mWh);
    endl(scr);
}

static void axis_row(Screen *scr, const char *name, const AxisMeasurement *m,
                     const PIDAxisStatistics *a, bool have)
{
    char cmd[16] = "  n/a";
    char err[16] = "  n/a";
    char settle[24] = "    -";

    if (have && m->command_valid) snprintf(cmd, sizeof(cmd), "%5.0f", m->command_deg);
    if (have && m->pid.error_valid) snprintf(err, sizeof(err), "%+5.0f", m->pid.error_pct);
    if (a->settle_events > 0u) {
        snprintf(settle, sizeof(settle), "%5.1f s", pid_mean_settle_ms(a) / 1000.0);
    }
    put(scr, "   %-10s %s   %s   %5.2f %5.2f %5.1f   %5.1f %%   %-8s %5.1f/min %4u",
        name, cmd, err, pid_mae(a), pid_rmse(a), a->max_abs_error,
        pid_deadzone_fraction(a) * 100.0, settle, pid_changes_per_minute(a),
        (unsigned)a->disturbances);
    endl(scr);
}

size_t dashboard_console_format(const DashboardView *v, char *out,
                                size_t capacity, bool use_colour)
{
    Screen scr;
    const SystemState *st = v->state;
    const TelemetrySample *s = &st->latest;
    const bool have = st->has_sample;
    const char *link_colour;
    char buf_a[32], buf_b[32], buf_c[32], buf_d[32], buf_e[32];
    PanelComparison cmp;
    int i;

    if (out == NULL || capacity == 0u) {
        return 0;
    }
    scr.out = out;
    scr.capacity = capacity;
    scr.length = 0;
    scr.colour = use_colour;
    out[0] = '\0';

    /* --- title --- */
    format_duration(buf_a, sizeof(buf_a), v->run_time_ms);
    put(&scr, " %sHelioGrid Monitor%s   ", col(&scr, C_BOLD C_CYAN), col(&scr, C_RESET));
    if (v->simulated) {
        put(&scr, "%s[ SIMULATED DATA - NOT REAL MEASUREMENTS ]%s",
            col(&scr, C_BOLD C_MAG), col(&scr, C_RESET));
    } else {
        put(&scr, "[ live device ]");
    }
    put(&scr, "   run %s", buf_a);
    endl(&scr);

    switch (st->link) {
    case HG_LINK_ONLINE: link_colour = C_GREEN;  break;
    case HG_LINK_STALE:  link_colour = C_YELLOW; break;
    default:             link_colour = C_RED;    break;
    }
    put(&scr, " Link: %s%-20s%s Source: %-18s Header: %s",
        col(&scr, link_colour), data_manager_link_text(st->link), col(&scr, C_RESET),
        v->source_name,
        !st->header_seen ? "not seen" : (st->header_matches ? "OK" : "MISMATCH"));
    endl(&scr);
    if (have) {
        put(&scr, " Sample #%lu  device uptime %.1f s  protocol v%u%s  restarts %lu  gaps %lu",
            (unsigned long)s->sequence, s->device_uptime_ms / 1000.0,
            (unsigned)s->protocol_version,
            s->protocol_version == 2 ? " (PROVISIONAL)" : "",
            (unsigned long)st->device_restarts, (unsigned long)st->gaps);
        if (s->status_flags & HG_STATUS_FW_MOCK) {
            put(&scr, "  %sFIRMWARE IN MOCK MODE%s", col(&scr, C_YELLOW), col(&scr, C_RESET));
        }
    } else {
        put(&scr, " No valid sample yet.");
    }
    endl(&scr);
    put(&scr, " %s", "-----------------------------------------------------------------------------");
    endl(&scr);

    /* --- power and energy --- */
    put(&scr, " %sPOWER%s (measured by INA219)", col(&scr, C_BOLD), col(&scr, C_RESET));
    endl(&scr);
    power_row(&scr, "Solar", &s->solar, &v->energy->solar, have);
    power_row(&scr, "Load", &s->load, &v->energy->load, have);
    put(&scr, "   Energy balance (solar - load, between the two sensors): %+.3f mWh",
        energy_balance_mWh(v->energy));
    endl(&scr);

    put(&scr, " %sBATTERY%s  ", col(&scr, C_BOLD), col(&scr, C_RESET));
    if (have && s->battery_valid) {
        put(&scr, "%.3f V  band %s  %s(voltage band only, no state of charge)%s",
            s->battery_V, protocol_battery_level_text(s->battery_level),
            col(&scr, C_DIM), col(&scr, C_RESET));
    } else {
        put(&scr, "n/a");
    }
    endl(&scr);

    put(&scr, " %sENERGY MANAGEMENT%s (firmware commands)  source %s  critical %s  secondary %s%s",
        col(&scr, C_BOLD), col(&scr, C_RESET),
        have ? protocol_source_text(s->source) : "n/a",
        have ? protocol_switch_text(s->critical_load) : "n/a",
        have ? protocol_switch_text(s->secondary_load) : "n/a",
        (have && !s->commands_valid) ? "  (no valid decision)" : "");
    endl(&scr);
    format_duration(buf_a, sizeof(buf_a), v->energy->solar_source_ms);
    format_duration(buf_b, sizeof(buf_b), v->energy->battery_source_ms);
    format_duration(buf_c, sizeof(buf_c), v->energy->critical_on_ms);
    format_duration(buf_d, sizeof(buf_d), v->energy->secondary_on_ms);
    format_duration(buf_e, sizeof(buf_e), v->energy->observed_ms);
    put(&scr, "   on solar %s  on battery %s  critical ON %s  secondary ON %s  (of %s)",
        buf_a, buf_b, buf_c, buf_d, buf_e);
    endl(&scr);
    put(&scr, "   source switches %lu  load-shed events %lu",
        (unsigned long)v->energy->source_switches,
        (unsigned long)v->energy->secondary_shed_events);
    endl(&scr);

    /* --- tracking --- */
    put(&scr, " %sTRACKING%s  cmd = commanded angle (no position feedback), error = light imbalance",
        col(&scr, C_BOLD), col(&scr, C_RESET));
    endl(&scr);
    put(&scr, "   %-10s %5s   %5s   %5s %5s %5s   %7s   %-8s %9s %4s",
        "axis", "cmd", "err%", "MAE", "RMSE", "max", "deadband", "settle", "moves", "dist");
    endl(&scr);
    axis_row(&scr, "Horizontal", &s->horizontal, &v->pid->horizontal, have);
    axis_row(&scr, "Vertical", &s->vertical, &v->pid->vertical, have);
    put(&scr, "   LDR (TL TR BL BR):");
    if (have && s->ldr_valid) {
        for (i = 0; i < HG_LDR_COUNT; ++i) put(&scr, " %4u", (unsigned)s->ldr[i]);
    } else {
        put(&scr, " n/a");
    }
    put(&scr, "   servos %s", have ? (s->servos_enabled ? "enabled" : "disabled") : "n/a");
    endl(&scr);

    /* --- fixed vs tracked --- */
    cmp = energy_compare(v->energy, v->baseline);
    put(&scr, " %sFIXED vs TRACKED%s  ", col(&scr, C_BOLD), col(&scr, C_RESET));
    if (v->baseline == NULL || !v->baseline->loaded) {
        put(&scr, "no baseline loaded (use --baseline <fixed-panel CSV>)");
    } else if (!cmp.available) {
        put(&scr, "baseline loaded, waiting for enough tracked data");
    } else {
        put(&scr, "tracked %.1f mW  vs fixed %.1f mW  ->  %+.1f %%%s",
            cmp.tracked_mean_mW, cmp.baseline_mean_mW, cmp.gain_pct,
            v->baseline->simulated ? "  (baseline is SIMULATED)" : "");
    }
    endl(&scr);

    /* --- graphs --- */
    chart(&scr, v->history, SERIES_SOLAR, "Solar power", "mW", false);
    chart(&scr, v->history, SERIES_LOAD, "Load power", "mW", false);
    chart(&scr, v->history, SERIES_H_ERR, "Horizontal error", "%", true);
    chart(&scr, v->history, SERIES_V_ERR, "Vertical error", "%", true);

    /* --- communication --- */
    put(&scr, " %sCOMM%s  bytes %llu  lines %lu  valid %lu  rejected %lu  other %lu  too long %lu  rx lost %lu  serial err %lu",
        col(&scr, C_BOLD), col(&scr, C_RESET),
        (unsigned long long)st->comm.bytes_received,
        (unsigned long)st->comm.lines_total, (unsigned long)st->comm.lines_telemetry,
        (unsigned long)st->comm.lines_rejected, (unsigned long)st->comm.lines_other,
        (unsigned long)st->comm.lines_too_long, (unsigned long)st->comm.rx_overflow_bytes,
        (unsigned long)st->comm.serial_errors);
    endl(&scr);
    put(&scr, "   reject reasons:");
    for (i = 1; i < HG_PARSE_RESULT_COUNT; ++i) {
        if (st->comm.reject_reason[i] > 0u) {
            put(&scr, " %s=%lu", parser_result_text((HgParseResult)i),
                (unsigned long)st->comm.reject_reason[i]);
        }
    }
    endl(&scr);
    put(&scr, "   last error: %s", st->last_error[0] ? st->last_error : "none");
    endl(&scr);
    put(&scr, "   device says: %s", (v->device_message && v->device_message[0]) ? v->device_message : "-");
    endl(&scr);
    if (v->logging) {
        put(&scr, " CSV  %s  (%lu rows)", v->csv_path, (unsigned long)v->csv_rows);
    } else {
        put(&scr, " CSV  logging off");
    }
    endl(&scr);
    put(&scr, " %sKeys: q quit   p PING   s STATUS   h HEADER%s", col(&scr, C_DIM), col(&scr, C_RESET));
    endl(&scr);
    return scr.length;
}

void dashboard_console_begin(void)
{
    fputs("\x1b[2J\x1b[?25l", stdout);  /* clear screen, hide cursor */
    fflush(stdout);
}

void dashboard_console_render(const DashboardView *view)
{
    /* static: a 16 kB buffer is too big to put on the stack every frame,
     * and only one dashboard exists. It is private to this file. */
    static char screen[DASH_BUFFER_SIZE];
    dashboard_console_format(view, screen, sizeof(screen), true);
    fputs("\x1b[H", stdout);   /* cursor to top-left, then overwrite */
    fputs(screen, stdout);
    fputs("\x1b[J", stdout);   /* clear anything below */
    fflush(stdout);
}

void dashboard_console_end(void)
{
    fputs("\x1b[?25h\n", stdout);  /* show cursor again */
    fflush(stdout);
}

#ifndef HG_WITH_RAYLIB
/* Built without raylib: the window is simply not available. */
bool dashboard_gui_available(void) { return false; }
bool dashboard_gui_open(int width, int height) { (void)width; (void)height; return false; }
bool dashboard_gui_render(const DashboardView *view) { (void)view; return false; }
void dashboard_gui_close(void) { }
int  dashboard_gui_poll_key(void) { return -1; }
#endif
