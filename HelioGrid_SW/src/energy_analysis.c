/**
 * @file    energy_analysis.c
 * @brief   Energy statistics and fixed-vs-tracked comparison.
 */
#include "energy_analysis.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "logger.h"

#define MS_PER_HOUR 3600000.0

void energy_init(EnergyStatistics *es)
{
    memset(es, 0, sizeof(*es));
}

/** Adds one valid power value at time t (device timeline) to a channel. */
static void channel_add(PowerChannelStats *ch, double power_mW,
                        uint64_t timeline_ms, uint32_t segment)
{
    ch->samples++;
    ch->sum_mW += power_mW;
    if (ch->samples == 1u || power_mW > ch->max_mW) {
        ch->max_mW = power_mW;
    }

    if (ch->have_last) {
        const uint64_t dt = timeline_ms - ch->last_timeline_ms;
        if (segment == ch->last_segment && timeline_ms >= ch->last_timeline_ms &&
            dt <= HG_MAX_INTEGRATION_GAP_MS) {
            /* Trapezoid: average of the two end powers times the time.
             * mW * ms / 3 600 000 = mWh. */
            ch->energy_mWh    += (ch->last_mW + power_mW) * 0.5 * (double)dt / MS_PER_HOUR;
            ch->integrated_ms += dt;
        } else {
            ch->skipped_intervals++;
        }
    }
    ch->have_last        = true;
    ch->last_mW          = power_mW;
    ch->last_timeline_ms = timeline_ms;
    ch->last_segment     = segment;
}

void energy_update(EnergyStatistics *es, const TelemetrySample *s)
{
    if (s->solar.valid) {
        channel_add(&es->solar, s->solar.power_mW, s->timeline_ms, s->segment);
    }
    if (s->load.valid) {
        channel_add(&es->load, s->load.power_mW, s->timeline_ms, s->segment);
    }

    /* Durations: the previous state held during [previous, this sample). */
    if (es->have_prev && s->dt_valid && s->segment == es->prev_segment) {
        const uint64_t dt = s->dt_ms;
        es->observed_ms += dt;
        if (es->prev_critical == HG_SWITCH_ON)    es->critical_on_ms    += dt;
        if (es->prev_secondary == HG_SWITCH_ON)   es->secondary_on_ms   += dt;
        if (es->prev_source == HG_SOURCE_SOLAR)   es->solar_source_ms   += dt;
        if (es->prev_source == HG_SOURCE_BATTERY) es->battery_source_ms += dt;

        if (es->prev_source != HG_SOURCE_UNKNOWN && s->source != HG_SOURCE_UNKNOWN &&
            es->prev_source != s->source) {
            es->source_switches++;
        }
        if (es->prev_secondary == HG_SWITCH_ON && s->secondary_load == HG_SWITCH_OFF) {
            es->secondary_shed_events++;
        }
    }
    es->have_prev      = true;
    es->prev_segment   = s->segment;
    es->prev_source    = s->source;
    es->prev_critical  = s->critical_load;
    es->prev_secondary = s->secondary_load;
}

double energy_avg_power_mW(const PowerChannelStats *ch)
{
    return ch->samples > 0u ? ch->sum_mW / (double)ch->samples : 0.0;
}

double energy_mean_integrated_mW(const PowerChannelStats *ch)
{
    return ch->integrated_ms > 0u
               ? ch->energy_mWh / ((double)ch->integrated_ms / MS_PER_HOUR)
               : 0.0;
}

double energy_balance_mWh(const EnergyStatistics *es)
{
    return es->solar.energy_mWh - es->load.energy_mWh;
}

/* ------------------------------------------------------------------------ */
/* Baseline CSV                                                              */
/* ------------------------------------------------------------------------ */

/** Splits a CSV line IN PLACE (our files never contain quoted commas).
 *  @return number of fields; pointers beyond max_fields are not stored. */
static size_t split_csv(char *line, char **fields, size_t max_fields)
{
    size_t count = 0;
    char  *p = line;

    if (max_fields == 0u) {
        return 0;
    }
    fields[count++] = p;
    for (; *p != '\0'; ++p) {
        if (*p == '\n' || *p == '\r') {
            *p = '\0';
            break;
        }
        if (*p == ',') {
            *p = '\0';
            if (count < max_fields) {
                fields[count] = p + 1;
            }
            count++;
        }
    }
    return count;
}

static int find_column(char **fields, size_t count, const char *name)
{
    size_t i;
    for (i = 0; i < count; ++i) {
        if (strcmp(fields[i], name) == 0) {
            return (int)i;
        }
    }
    return -1;
}

bool energy_load_baseline(const char *path, BaselineStats *out,
                          char *error, size_t error_size)
{
    enum { MAX_COLS = 64 };
    char   line[2048];
    char  *fields[MAX_COLS];
    size_t count;
    int    col_time, col_segment, col_power, col_source;
    FILE  *f;
    PowerChannelStats ch;

    memset(out, 0, sizeof(*out));
    memset(&ch, 0, sizeof(ch));

    f = fopen(path, "r");
    if (f == NULL) {
        snprintf(error, error_size, "cannot open baseline file: %s", path);
        return false;
    }
    if (fgets(line, (int)sizeof(line), f) == NULL) {
        fclose(f);
        snprintf(error, error_size, "baseline file is empty: %s", path);
        return false;
    }
    count = split_csv(line, fields, MAX_COLS);
    if (count > MAX_COLS) {
        count = MAX_COLS;
    }
    col_time    = find_column(fields, count, HG_COL_TIMELINE);
    col_segment = find_column(fields, count, HG_COL_SEGMENT);
    col_power   = find_column(fields, count, HG_COL_SOLAR_POWER);
    col_source  = find_column(fields, count, HG_COL_DATA_SOURCE);
    if (col_time < 0 || col_segment < 0 || col_power < 0) {
        fclose(f);
        snprintf(error, error_size,
                 "baseline file is not a HelioGrid sample log: %s", path);
        return false;
    }

    while (fgets(line, (int)sizeof(line), f) != NULL) {
        char *end = NULL;
        unsigned long long t;
        unsigned long seg;
        double p;
        size_t n = split_csv(line, fields, MAX_COLS);

        if (n <= (size_t)col_time || n <= (size_t)col_segment ||
            n <= (size_t)col_power) {
            continue;  /* short / broken row: skip it */
        }
        out->rows++;
        if (col_source >= 0 && n > (size_t)col_source &&
            strcmp(fields[col_source], "SIMULATED") == 0) {
            out->simulated = true;
        }
        if (fields[col_power][0] == '\0') {
            continue;  /* empty cell = measurement missing */
        }
        errno = 0;
        t = strtoull(fields[col_time], &end, 10);
        if (errno != 0 || *end != '\0') continue;
        seg = strtoul(fields[col_segment], &end, 10);
        if (errno != 0 || *end != '\0') continue;
        p = strtod(fields[col_power], &end);
        if (errno != 0 || *end != '\0') continue;

        channel_add(&ch, p, (uint64_t)t, (uint32_t)seg);
    }
    fclose(f);

    if (ch.samples == 0u) {
        snprintf(error, error_size, "baseline file has no solar power data: %s",
                 path);
        return false;
    }
    out->loaded        = true;
    out->valid_samples = ch.samples;
    out->avg_solar_mW  = energy_avg_power_mW(&ch);
    out->max_solar_mW  = ch.max_mW;
    out->energy_mWh    = ch.energy_mWh;
    out->integrated_ms = ch.integrated_ms;
    snprintf(out->path, sizeof(out->path), "%s", path);
    return true;
}

PanelComparison energy_compare(const EnergyStatistics *es,
                               const BaselineStats *baseline)
{
    PanelComparison c;
    memset(&c, 0, sizeof(c));

    if (baseline == NULL || !baseline->loaded || baseline->integrated_ms == 0u ||
        es->solar.integrated_ms == 0u) {
        return c;
    }
    c.tracked_mean_mW  = energy_mean_integrated_mW(&es->solar);
    c.baseline_mean_mW = baseline->energy_mWh /
                         ((double)baseline->integrated_ms / MS_PER_HOUR);
    if (c.baseline_mean_mW <= 0.0) {
        return c;  /* cannot divide by a zero baseline */
    }
    c.gain_pct  = (c.tracked_mean_mW - c.baseline_mean_mW) / c.baseline_mean_mW * 100.0;
    c.available = true;
    return c;
}
