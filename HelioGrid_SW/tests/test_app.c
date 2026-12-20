/**
 * @file    test_app.c
 * @brief   Application: options, initialisation, pipeline, and integration
 *          tests that run the simulator through the full pipeline.
 *
 * The integration tests use a fake clock (a plain counter) instead of the
 * real one, so 12 simulated minutes run in well under a second.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "application.h"
#include "dashboard.h"
#include "test_framework.h"

static Application *new_app(bool simulate, bool extended, const char *csv)
{
    AppOptions opt;
    char err[256];
    Application *app = calloc(1, sizeof(*app));
    app_default_options(&opt);
    opt.simulate = simulate;
    opt.sim_extended = extended;
    opt.quiet = true;
    if (csv == NULL) {
        opt.no_csv = true;
    } else {
        snprintf(opt.csv_path, sizeof(opt.csv_path), "%s", csv);
    }
    if (app == NULL || !app_init(app, &opt, 1000000, err, sizeof(err))) {
        printf("    app_init failed: %s\n", err);
        free(app);
        return NULL;
    }
    return app;
}

static void test_args(void)
{
    AppOptions o;
    char err[128];
    char *ok_args[] = {"hg", "--port", "COM7", "--baud", "57600", "--sim-ext",
                       "--seed", "9", "--speed", "5", "--csv", "x.csv",
                       "--duration", "30", "--quiet", "--no-reconnect"};
    char *bad_value[] = {"hg", "--baud", "fast"};
    char *missing[]   = {"hg", "--port"};
    char *unknown[]   = {"hg", "--colour"};
    char *help[]      = {"hg", "-h"};

    app_default_options(&o);
    CHECK(o.baud == 115200u && strcmp(o.port, "COM3") == 0 && o.reconnect);
    CHECK(app_parse_args(16, ok_args, &o, err, sizeof(err)) == HG_ARGS_OK);
    CHECK(strcmp(o.port, "COM7") == 0);
    CHECK(o.baud == 57600u);
    CHECK(o.simulate && o.sim_extended);
    CHECK(o.sim_seed == 9u);
    CHECK_NEAR(o.sim_speed, 5.0, 1e-9);
    CHECK(strcmp(o.csv_path, "x.csv") == 0);
    CHECK(o.duration_s == 30u && o.quiet && !o.reconnect);

    app_default_options(&o);
    CHECK(app_parse_args(3, bad_value, &o, err, sizeof(err)) == HG_ARGS_ERROR);
    CHECK(app_parse_args(2, missing, &o, err, sizeof(err)) == HG_ARGS_ERROR);
    CHECK(app_parse_args(2, unknown, &o, err, sizeof(err)) == HG_ARGS_ERROR);
    CHECK(strstr(err, "--colour") != NULL);
    CHECK(app_parse_args(2, help, &o, err, sizeof(err)) == HG_ARGS_HELP);
}

static void test_app_init_and_errors(void)
{
    AppOptions opt;
    char err[256];
    Application *app = calloc(1, sizeof(*app));

    /* Simulation, no CSV: works. */
    app_default_options(&opt);
    opt.simulate = true;
    opt.no_csv = true;
    CHECK(app_init(app, &opt, 5000, err, sizeof(err)));
    CHECK(app->running);
    CHECK(data_manager_state(&app->data)->simulated);
    CHECK(strstr(app->source_name, "SIMULATOR") != NULL);
    app_shutdown(app);

    /* Explicit CSV path in a missing folder: start-up error. */
    opt.no_csv = false;
    snprintf(opt.csv_path, sizeof(opt.csv_path), "no_such_folder/run.csv");
    CHECK(!app_init(app, &opt, 5000, err, sizeof(err)));

    /* Baseline file missing: start-up error. */
    opt.no_csv = true;
    snprintf(opt.baseline_path, sizeof(opt.baseline_path), "data/nope.csv");
    CHECK(!app_init(app, &opt, 5000, err, sizeof(err)));

    /* Real port that does not exist: NOT fatal, keeps retrying. */
    app_default_options(&opt);
    snprintf(opt.port, sizeof(opt.port), "COM250");
    opt.no_csv = true;
    CHECK(app_init(app, &opt, 5000, err, sizeof(err)));
    CHECK(!serial_is_open(&app->serial));
    app_poll(app, 5010);
    CHECK(data_manager_state(&app->data)->link == HG_LINK_DISCONNECTED);
    CHECK(data_manager_state(&app->data)->last_error[0] != '\0');
    app_shutdown(app);
    free(app);
}

static void test_pipeline_fragmented_and_multiple(void)
{
    Application *app = new_app(true, false, NULL);
    const char *two = VALID_V1_LINE "\n" VALID_V1_LINE "\n";
    size_t i;
    if (app == NULL) { CHECK(app != NULL); return; }

    /* One byte at a time: the worst possible fragmentation. */
    for (i = 0; VALID_V1_LINE[i] != '\0'; ++i) {
        app_feed_bytes(app, (const uint8_t *)&VALID_V1_LINE[i], 1, 2000);
    }
    CHECK(data_manager_state(&app->data)->comm.lines_telemetry == 0u);
    app_feed_bytes(app, (const uint8_t *)"\n", 1, 2000);
    CHECK(data_manager_state(&app->data)->comm.lines_telemetry == 1u);

    /* Two lines in one read. */
    app_feed_bytes(app, (const uint8_t *)two, strlen(two), 3000);
    CHECK(data_manager_state(&app->data)->comm.lines_telemetry == 3u);
    CHECK(app->energy.solar.samples == 3u);
    CHECK(app->pid.horizontal.samples == 3u);
    free(app);
}

static void test_pipeline_bad_line_keeps_state(void)
{
    Application *app = new_app(true, false, NULL);
    const char *bad = "HG,99999,1,2,3\n";
    const char *header = "#HG,wrong,header\n";
    const char *pong = "PONG\n";
    TelemetrySample before;
    if (app == NULL) { CHECK(app != NULL); return; }

    app_feed_bytes(app, (const uint8_t *)VALID_V1_LINE "\n",
                   strlen(VALID_V1_LINE) + 1u, 2000);
    before = data_manager_state(&app->data)->latest;
    app_feed_bytes(app, (const uint8_t *)bad, strlen(bad), 3000);
    CHECK(data_manager_state(&app->data)->comm.lines_rejected == 1u);
    CHECK(memcmp(&before, &data_manager_state(&app->data)->latest, sizeof(before)) == 0);
    CHECK(history_count(data_manager_history(&app->data)) == 1u);

    app_feed_bytes(app, (const uint8_t *)header, strlen(header), 3000);
    CHECK(data_manager_state(&app->data)->header_seen);
    CHECK(!data_manager_state(&app->data)->header_matches);
    app_feed_bytes(app, (const uint8_t *)pong, strlen(pong), 3000);
    CHECK(strcmp(app->device_message, "PONG") == 0);
    free(app);
}

/** Runs the simulator through the app for sim_seconds with a fake clock. */
static void run_simulated(Application *app, uint32_t sim_seconds)
{
    uint64_t now = 1000000;
    const uint64_t end = now + (uint64_t)sim_seconds * 1000u;
    for (; now <= end; now += 10u) {
        app_poll(app, now);
    }
}

static void test_integration_full_scenario(void)
{
    const char *csv = "data/test_integration.csv";
    Application *app;
    const SystemState *st;
    uint32_t i, solar_missing = 0, error_missing = 0;
    const HistoryBuffer *h;
    char summary[64];
    BaselineStats base;
    char err[256];

    remove(csv);
    app = new_app(true, false, csv);
    if (app == NULL) { CHECK(app != NULL); return; }
    run_simulated(app, 600);   /* one full 600 s scenario */
    st = data_manager_state(&app->data);

    /* ~600 lines sent; about 1 in 25 corrupted, plus merges. */
    CHECK(st->comm.lines_telemetry > 540u);
    CHECK(st->comm.lines_telemetry <= 600u);
    CHECK(st->comm.lines_rejected > 5u);
    CHECK(st->comm.lines_rejected == app->simulator.corrupted_sent ||
          st->comm.lines_rejected <= app->simulator.corrupted_sent);
    CHECK(st->header_seen && st->header_matches);
    CHECK(st->device_restarts == 1u);            /* the simulated reset */
    CHECK(app->simulator.chunks > 600u);          /* data was fragmented */
    CHECK(st->latest.status_flags & HG_STATUS_SIMULATED);
    CHECK(st->link == HG_LINK_ONLINE);

    /* Missing measurements were represented, not replaced by zeros. */
    h = data_manager_history(&app->data);
    for (i = 0; i < history_count(h); ++i) {
        const TelemetrySample *s = history_get(h, i);
        if (!s->solar.valid) solar_missing++;
        if (!s->horizontal.pid.error_valid) error_missing++;
    }
    CHECK(solar_missing >= 2u);     /* INA219 dropout */
    CHECK(error_missing >= 20u);    /* dark period */

    /* Energy management events happened. */
    CHECK(app->energy.source_switches >= 2u);
    CHECK(app->energy.secondary_shed_events >= 1u);
    CHECK(app->energy.solar.energy_mWh > 0.0);
    CHECK(app->energy.solar.skipped_intervals >= 1u);   /* across restart */

    /* PID: converged most of the time, but the shading disturbed it. */
    CHECK(app->pid.horizontal.disturbances >= 1u);
    CHECK(app->pid.horizontal.settle_events >= 1u);
    CHECK(pid_deadzone_fraction(&app->pid.horizontal) > 0.7);
    CHECK(app->pid.horizontal.command_travel_deg > 10.0);

    /* CSV rows match accepted samples; summary file written on shutdown. */
    CHECK(app->logger.rows_written == st->comm.lines_telemetry);
    {
        /* dashboard text builds and is labelled as simulated */
        static char text[16384];
        DashboardView v;
        memset(&v, 0, sizeof(v));
        v.state = st; v.history = h; v.energy = &app->energy; v.pid = &app->pid;
        v.baseline = &app->baseline; v.source_name = app->source_name;
        v.simulated = true; v.csv_path = csv; v.device_message = "";
        CHECK(dashboard_console_format(&v, text, sizeof(text), false) > 500u);
        CHECK(strstr(text, "SIMULATED DATA") != NULL);
        CHECK(strstr(text, "Solar power") != NULL);
        /* tiny buffer: no overflow, still a valid string */
        CHECK(dashboard_console_format(&v, text, 40, true) < 40u);
        CHECK(strlen(text) < 40u);
    }
    app_shutdown(app);
    free(app);

    snprintf(summary, sizeof(summary), "data/test_integration_summary.csv");
    {
        FILE *f = fopen(summary, "r");
        CHECK(f != NULL);
        if (f) fclose(f);
    }
    /* The recorded log can be used as a baseline file. */
    CHECK(energy_load_baseline(csv, &base, err, sizeof(err)));
    CHECK(base.simulated);
    CHECK(base.valid_samples > 500u);
    remove(csv);
    remove(summary);
}

static void test_integration_extended_format_and_commands(void)
{
    Application *app = new_app(true, true, NULL);
    const SystemState *st;
    if (app == NULL) { CHECK(app != NULL); return; }
    run_simulated(app, 30);
    st = data_manager_state(&app->data);
    CHECK(st->comm.lines_telemetry > 20u);
    CHECK(st->latest.protocol_version == 2u);
    CHECK(st->latest.sequence_from_fw);
    CHECK(st->latest.horizontal.pid.output_valid);
    CHECK(app->pid.horizontal.output_samples > 0u);

    /* Commands are answered by the simulated firmware. */
    CHECK(app_send_command(app, HG_CMD_PING));
    {
        uint64_t now = 1000000 + 30000;
        int k;
        for (k = 0; k < 50; ++k) app_poll(app, now + (uint64_t)k);
    }
    CHECK(strcmp(app->device_message, "PONG") == 0);
    free(app);
}

static void test_integration_deterministic(void)
{
    /* Same seed -> same result: makes failures reproducible. */
    Application *a = new_app(true, false, NULL);
    Application *b = new_app(true, false, NULL);
    if (a == NULL || b == NULL) { CHECK(a && b); free(a); free(b); return; }
    run_simulated(a, 120);
    run_simulated(b, 120);
    CHECK(data_manager_state(&a->data)->comm.lines_telemetry ==
          data_manager_state(&b->data)->comm.lines_telemetry);
    CHECK_NEAR(a->energy.solar.energy_mWh, b->energy.solar.energy_mWh, 1e-12);
    free(a);
    free(b);
}

void run_application_tests(void)
{
    RUN(test_args);
    RUN(test_app_init_and_errors);
    RUN(test_pipeline_fragmented_and_multiple);
    RUN(test_pipeline_bad_line_keeps_state);
    RUN(test_integration_full_scenario);
    RUN(test_integration_extended_format_and_commands);
    RUN(test_integration_deterministic);
}
