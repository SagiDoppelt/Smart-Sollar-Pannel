/**
 * @file    test_analysis.c
 * @brief   Energy analysis and PID analysis with hand-calculated values.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "data_manager.h"
#include "energy_analysis.h"
#include "logger.h"
#include "pid_analysis.h"
#include "test_framework.h"

/** A sample with chosen power values, timeline and segment. */
static TelemetrySample power_sample(uint64_t t_ms, uint32_t segment,
                                    double solar_mW, double load_mW,
                                    uint32_t dt_ms, bool dt_valid)
{
    TelemetrySample s;
    memset(&s, 0, sizeof(s));
    s.timeline_ms = t_ms;
    s.segment = segment;
    s.dt_ms = dt_ms;
    s.dt_valid = dt_valid;
    s.solar.valid = solar_mW >= 0.0;
    s.solar.power_mW = (float)solar_mW;
    s.load.valid = load_mW >= 0.0;
    s.load.power_mW = (float)load_mW;
    s.source = HG_SOURCE_BATTERY;
    s.critical_load = HG_SWITCH_ON;
    s.secondary_load = HG_SWITCH_OFF;
    return s;
}

static void test_energy_constant_power_one_hour(void)
{
    EnergyStatistics es;
    uint32_t i;
    energy_init(&es);
    /* 1000 mW for 3600 s, one sample per second -> 1000 mWh. */
    for (i = 0; i <= 3600u; ++i) {
        TelemetrySample s = power_sample((uint64_t)i * 1000u, 0, 1000.0, 250.0,
                                         1000u, i > 0u);
        energy_update(&es, &s);
    }
    CHECK_NEAR(es.solar.energy_mWh, 1000.0, 1e-6);
    CHECK_NEAR(es.load.energy_mWh, 250.0, 1e-6);
    CHECK_NEAR(energy_balance_mWh(&es), 750.0, 1e-6);
    CHECK_NEAR(energy_avg_power_mW(&es.solar), 1000.0, 1e-9);
    CHECK_NEAR(energy_mean_integrated_mW(&es.solar), 1000.0, 1e-6);
    CHECK(es.observed_ms == 3600000u);
    CHECK(es.critical_on_ms == 3600000u);
    CHECK(es.secondary_on_ms == 0u);
    CHECK(es.battery_source_ms == 3600000u);
}

static void test_energy_trapezoid_uses_real_dt(void)
{
    EnergyStatistics es;
    TelemetrySample s;
    energy_init(&es);
    /* 0 mW at t=0, 360 mW at t=2 s (irregular interval):
     * area = (0+360)/2 * 2 s = 360 mW*s = 0.1 mWh. */
    s = power_sample(0, 0, 0.0, 0.0, 0, false);       energy_update(&es, &s);
    s = power_sample(2000, 0, 360.0, 0.0, 2000, true); energy_update(&es, &s);
    CHECK_NEAR(es.solar.energy_mWh, 0.1, 1e-9);
    CHECK_NEAR(es.solar.max_mW, 360.0, 1e-9);
    CHECK_NEAR(energy_avg_power_mW(&es.solar), 180.0, 1e-9);
}

static void test_energy_skips_gaps_restarts_missing(void)
{
    EnergyStatistics es;
    TelemetrySample s;
    energy_init(&es);
    s = power_sample(0, 0, 3600.0, 0.0, 0, false);       energy_update(&es, &s);
    s = power_sample(1000, 0, 3600.0, 0.0, 1000, true);  energy_update(&es, &s);
    CHECK_NEAR(es.solar.energy_mWh, 1.0, 1e-9);          /* 3600 mW * 1 s */
    /* Missing solar measurement: nothing added, nothing invented. */
    s = power_sample(2000, 0, -1.0, 0.0, 1000, true);    energy_update(&es, &s);
    CHECK(es.solar.samples == 2u);
    /* Next valid sample 2 s after the last valid one: still integrated. */
    s = power_sample(3000, 0, 3600.0, 0.0, 1000, true);  energy_update(&es, &s);
    CHECK_NEAR(es.solar.energy_mWh, 3.0, 1e-9);
    /* Too long a gap (10 s): skipped. */
    s = power_sample(13000, 0, 3600.0, 0.0, 10000, true); energy_update(&es, &s);
    CHECK_NEAR(es.solar.energy_mWh, 3.0, 1e-9);
    CHECK(es.solar.skipped_intervals == 1u);
    /* New segment (restart): skipped even if close in time. */
    s = power_sample(14000, 1, 3600.0, 0.0, 1000, false); energy_update(&es, &s);
    CHECK_NEAR(es.solar.energy_mWh, 3.0, 1e-9);
    CHECK(es.solar.skipped_intervals == 2u);
}

static void test_energy_durations_and_switches(void)
{
    EnergyStatistics es;
    TelemetrySample s;
    energy_init(&es);
    s = power_sample(0, 0, 100, 50, 0, false);
    s.source = HG_SOURCE_BATTERY; s.secondary_load = HG_SWITCH_ON;
    energy_update(&es, &s);
    s = power_sample(1000, 0, 100, 50, 1000, true);
    s.source = HG_SOURCE_SOLAR; s.secondary_load = HG_SWITCH_ON;
    energy_update(&es, &s);
    s = power_sample(3000, 0, 100, 50, 2000, true);
    s.source = HG_SOURCE_SOLAR; s.secondary_load = HG_SWITCH_OFF;
    energy_update(&es, &s);
    s = power_sample(4000, 0, 100, 50, 1000, true);
    s.source = HG_SOURCE_BATTERY; s.secondary_load = HG_SWITCH_OFF;
    energy_update(&es, &s);

    CHECK(es.battery_source_ms == 1000u);   /* first interval */
    CHECK(es.solar_source_ms == 3000u);     /* next two intervals */
    CHECK(es.secondary_on_ms == 3000u);
    CHECK(es.source_switches == 2u);
    CHECK(es.secondary_shed_events == 1u);
    CHECK(es.observed_ms == 4000u);
}

static void test_energy_baseline_comparison(void)
{
    const char *path = "data/test_baseline.csv";
    CsvLogger log;
    BaselineStats base;
    EnergyStatistics es;
    char err[256];
    uint32_t i;

    /* Write a "fixed panel" log: constant 500 mW for 60 s. */
    remove(path);
    logger_init(&log);
    CHECK(logger_open(&log, path, false, err, sizeof(err)));
    for (i = 0; i <= 60u; ++i) {
        TelemetrySample s = power_sample((uint64_t)i * 1000u, 0, 500.0, 100.0,
                                         1000u, i > 0u);
        s.host_time_ms = 1797765271936ULL + i * 1000u;
        logger_write_sample(&log, &s);
    }
    logger_close(&log);

    CHECK(energy_load_baseline(path, &base, err, sizeof(err)));
    CHECK(base.loaded);
    CHECK(base.valid_samples == 61u);
    CHECK_NEAR(base.avg_solar_mW, 500.0, 1e-6);
    CHECK(base.integrated_ms == 60000u);
    CHECK(!base.simulated);

    /* Tracked run: 650 mW -> +30 %. */
    energy_init(&es);
    for (i = 0; i <= 60u; ++i) {
        TelemetrySample s = power_sample((uint64_t)i * 1000u, 0, 650.0, 100.0,
                                         1000u, i > 0u);
        energy_update(&es, &s);
    }
    {
        const PanelComparison c = energy_compare(&es, &base);
        CHECK(c.available);
        CHECK_NEAR(c.baseline_mean_mW, 500.0, 1e-6);
        CHECK_NEAR(c.tracked_mean_mW, 650.0, 1e-6);
        CHECK_NEAR(c.gain_pct, 30.0, 1e-6);
    }
    remove(path);

    /* Bad baseline files. */
    CHECK(!energy_load_baseline("data/does_not_exist.csv", &base, err, sizeof(err)));
    {
        FILE *f = fopen(path, "w");
        if (f) { fputs("a,b,c\n1,2,3\n", f); fclose(f); }
        CHECK(!energy_load_baseline(path, &base, err, sizeof(err)));
        CHECK(strstr(err, "not a HelioGrid") != NULL);
        remove(path);
    }
    /* No baseline: comparison not available. */
    memset(&base, 0, sizeof(base));
    CHECK(!energy_compare(&es, &base).available);
}

/* ---------------------------------------------------------------------- */

static TelemetrySample error_sample(uint64_t t_ms, double h_err, double v_err,
                                    double h_cmd, bool first)
{
    TelemetrySample s;
    memset(&s, 0, sizeof(s));
    s.timeline_ms = t_ms;
    s.dt_ms = 1000;
    s.dt_valid = !first;
    s.horizontal.pid.error_valid = true;
    s.horizontal.pid.error_pct = (float)h_err;
    s.vertical.pid.error_valid = true;
    s.vertical.pid.error_pct = (float)v_err;
    s.horizontal.command_valid = true;
    s.horizontal.command_deg = (float)h_cmd;
    s.vertical.command_valid = true;
    s.vertical.command_deg = 90.0f;
    return s;
}

static void test_pid_error_metrics(void)
{
    PIDStatistics ps;
    const double errs[] = {0, 10, -10, 0};
    uint32_t i;
    pid_init(&ps);
    for (i = 0; i < 4u; ++i) {
        TelemetrySample s = error_sample(i * 1000u, errs[i], 0, 90, i == 0u);
        pid_update(&ps, &s);
    }
    CHECK(ps.horizontal.samples == 4u);
    CHECK_NEAR(pid_mean_error(&ps.horizontal), 0.0, 1e-9);
    CHECK_NEAR(pid_mae(&ps.horizontal), 5.0, 1e-9);
    CHECK_NEAR(pid_rmse(&ps.horizontal), 7.0710678, 1e-6);   /* sqrt(200/4) */
    CHECK_NEAR(ps.horizontal.max_abs_error, 10.0, 1e-9);
    /* Intervals: [0..1] earlier inside, [1..2] outside, [2..3] outside. */
    CHECK(ps.horizontal.observed_ms == 3000u);
    CHECK(ps.horizontal.deadzone_ms == 1000u);
    CHECK_NEAR(pid_deadzone_fraction(&ps.horizontal), 1.0 / 3.0, 1e-9);
    CHECK_NEAR(pid_deadzone_fraction(&ps.vertical), 1.0, 1e-9);
    CHECK(!ps.horizontal.output_samples);
}

static void test_pid_settling_time(void)
{
    PIDStatistics ps;
    /* t(s):  0  1  2   3   4   5  6  7  8  9
     * err :  0  0  20  12  5   0  0  0  0  0
     * Leaves the band at t=2, back inside at t=5, stays >= 3 s (t=8)
     * -> settling time = 5 - 2 = 3 s, confirmed at t=8. */
    const double errs[] = {0, 0, 20, 12, 5, 0, 0, 0, 0, 0};
    uint32_t i;
    pid_init(&ps);
    for (i = 0; i < 10u; ++i) {
        TelemetrySample s = error_sample(i * 1000u, errs[i], 0, 90, i == 0u);
        pid_update(&ps, &s);
    }
    CHECK(ps.horizontal.disturbances == 1u);
    CHECK(ps.horizontal.settle_events == 1u);
    CHECK_NEAR(ps.horizontal.settle_last_ms, 3000.0, 1e-9);
    CHECK_NEAR(pid_mean_settle_ms(&ps.horizontal), 3000.0, 1e-9);
    CHECK(ps.horizontal.phase == HG_SETTLE_SETTLED);

    /* A short return to the band (< hold time) does not count. */
    pid_init(&ps);
    {
        const double e2[] = {0, 20, 0, 20, 0, 0, 0, 0};
        for (i = 0; i < 8u; ++i) {
            TelemetrySample s = error_sample(i * 1000u, e2[i], 0, 90, i == 0u);
            pid_update(&ps, &s);
        }
    }
    CHECK(ps.horizontal.disturbances == 1u);
    CHECK(ps.horizontal.settle_events == 1u);
    CHECK_NEAR(ps.horizontal.settle_last_ms, 3000.0, 1e-9); /* 1 s -> 4 s */
}

static void test_pid_command_activity_and_invalid(void)
{
    PIDStatistics ps;
    TelemetrySample s;
    pid_init(&ps);
    s = error_sample(0, 0, 0, 90, true);    pid_update(&ps, &s);
    s = error_sample(1000, 0, 0, 92, false); pid_update(&ps, &s);
    s = error_sample(2000, 0, 0, 92, false); pid_update(&ps, &s);
    s = error_sample(3000, 0, 0, 87, false); pid_update(&ps, &s);
    CHECK_NEAR(ps.horizontal.command_travel_deg, 7.0, 1e-9);
    CHECK(ps.horizontal.command_changes == 2u);
    CHECK_NEAR(pid_changes_per_minute(&ps.horizontal), 2.0 / (3000.0 / 60000.0), 1e-6);

    /* Error not available (too dark): no statistics change, phase reset. */
    s = error_sample(4000, 0, 0, 87, false);
    s.horizontal.pid.error_valid = false;
    pid_update(&ps, &s);
    CHECK(ps.horizontal.samples == 4u);
    CHECK(ps.horizontal.phase == HG_SETTLE_UNKNOWN);

    /* PID output present (provisional format). */
    s = error_sample(5000, 0, 0, 87, false);
    s.horizontal.pid.output_valid = true;
    s.horizontal.pid.output_deg = -0.5f;
    pid_update(&ps, &s);
    CHECK_NEAR(pid_mean_abs_output(&ps.horizontal), 0.5, 1e-9);
}

void run_analysis_tests(void)
{
    RUN(test_energy_constant_power_one_hour);
    RUN(test_energy_trapezoid_uses_real_dt);
    RUN(test_energy_skips_gaps_restarts_missing);
    RUN(test_energy_durations_and_switches);
    RUN(test_energy_baseline_comparison);
    RUN(test_pid_error_metrics);
    RUN(test_pid_settling_time);
    RUN(test_pid_command_activity_and_invalid);
}
