/**
 * @file    test_transport.c
 * @brief   Replay transport, link loss / recovery, reconnect timing and the
 *          dashboard fed with mock data (added during the no-hardware V&V).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "application.h"
#include "dashboard.h"
#include "test_framework.h"

#define REPLAY_FILE "data/test_replay_input.txt"

/* A small capture as the firmware would send it: boot text, header, CRLF
 * line ends, one corrupted line, a PONG, and a last line cut in half. */
static void write_replay_file(void)
{
    FILE *f = fopen(REPLAY_FILE, "wb");
    int i;
    if (f == NULL) return;
    fprintf(f, "# HelioGrid started\r\n%s\r\n", protocol_expected_header());
    for (i = 1; i <= 20; ++i) {
        fprintf(f, "HG,%d,512,512,512,512,0,0,90,90,0,6000,150,900,3700,100,370,"
                   "3700,NORM,ON,ON,SOLAR,1,0\r\n", i * 1000);
        if (i == 10) fprintf(f, "HG,10500,512,51#,512\r\nPONG\r\n");
    }
    fprintf(f, "HG,21000,512,512,5");   /* transmission cut: no newline */
    fclose(f);
}

static Application *replay_app(bool fast)
{
    AppOptions opt;
    char err[256];
    Application *app = calloc(1, sizeof(*app));
    app_default_options(&opt);
    snprintf(opt.replay_path, sizeof(opt.replay_path), "%s", REPLAY_FILE);
    opt.replay_fast = fast;
    opt.no_csv = true;
    opt.quiet = true;
    if (app == NULL || !app_init(app, &opt, 1000000, err, sizeof(err))) {
        printf("    app_init failed: %s\n", err);
        free(app);
        return NULL;
    }
    return app;
}

static void test_replay_options(void)
{
    AppOptions o;
    char err[128];
    char *args[] = {"hg", "--replay", "x.txt", "--fast", "--speed", "50"};
    char *missing[] = {"hg", "--replay"};
    app_default_options(&o);
    CHECK(app_parse_args(6, args, &o, err, sizeof(err)) == HG_ARGS_OK);
    CHECK(strcmp(o.replay_path, "x.txt") == 0);
    CHECK(o.replay_fast);
    CHECK_NEAR(o.sim_speed, 50.0, 1e-9);
    CHECK(app_parse_args(2, missing, &o, err, sizeof(err)) == HG_ARGS_ERROR);
}

static void test_replay_fast_whole_file(void)
{
    Application *app;
    const SystemState *st;
    AppOptions opt;
    char err[256];

    write_replay_file();
    app = replay_app(true);
    if (app == NULL) { CHECK(app != NULL); return; }
    CHECK(strstr(app->source_name, "REPLAY") != NULL);
    CHECK(!app_send_command(app, HG_CMD_PING));       /* a file cannot answer */
    app_poll(app, 1000010);
    app_poll(app, 1000020);
    st = data_manager_state(&app->data);
    CHECK(app->replay_eof);
    CHECK(st->comm.lines_telemetry == 20u);           /* 20 good lines */
    CHECK(st->comm.lines_rejected == 1u);             /* corrupted one */
    CHECK(st->header_seen && st->header_matches);
    CHECK(strcmp(app->device_message, "PONG") == 0);
    CHECK(st->simulated);                             /* never DEVICE */
    CHECK(st->link == HG_LINK_DISCONNECTED);          /* end of file */
    CHECK(st->latest.device_uptime_ms == 20000u);     /* half line not used */
    CHECK_NEAR(app->energy.solar.energy_mWh, 900.0 * 19.0 / 3600.0, 1e-6);
    app_shutdown(app);
    free(app);

    /* Missing replay file: start-up error. */
    app = calloc(1, sizeof(*app));
    app_default_options(&opt);
    snprintf(opt.replay_path, sizeof(opt.replay_path), "data/no_such_file.txt");
    opt.no_csv = true;
    CHECK(app != NULL && !app_init(app, &opt, 0, err, sizeof(err)));
    CHECK(strstr(err, "replay") != NULL);
    free(app);
}

/* Paced replay: 1 line per second of (fake) PC time, then the data stops
 * mid-file for 5 s -> STALE, then resumes -> ONLINE, then EOF -> DISCONNECTED. */
static void test_replay_paced_link_states(void)
{
    Application *app;
    const SystemState *st;
    uint64_t t = 1000000;

    write_replay_file();
    app = replay_app(false);
    if (app == NULL) { CHECK(app != NULL); return; }
    st = data_manager_state(&app->data);

    app_poll(app, t);
    CHECK(st->comm.lines_telemetry == 1u);            /* only the first line */
    CHECK(st->link == HG_LINK_ONLINE);
    app_poll(app, t + 500);
    CHECK(st->comm.lines_telemetry == 1u);            /* not due yet */
    app_poll(app, t + 1000);
    CHECK(st->comm.lines_telemetry == 2u);

    /* Communication interruption: nobody polls/feeds for 5 s of PC time.
     * We simulate it by only updating the link state. */
    data_manager_update_link(&app->data, true, t + 1000 + HG_STALE_TIMEOUT_MS + 1);
    CHECK(st->link == HG_LINK_STALE);
    /* Data resumes. */
    app_poll(app, t + 6000);
    CHECK(st->link == HG_LINK_ONLINE);

    for (t += 6000; !app->replay_eof && t < 2000000; t += 100) app_poll(app, t);
    CHECK(app->replay_eof);
    CHECK(st->comm.lines_telemetry == 20u);
    CHECK(st->link == HG_LINK_DISCONNECTED);
    app_shutdown(app);
    free(app);
    remove(REPLAY_FILE);
}

/* Serial port missing: retried every HG_RECONNECT_INTERVAL_MS, not more
 * often, and never counted as a reconnect while it keeps failing. */
static void test_reconnect_timing(void)
{
    AppOptions opt;
    char err[256];
    Application *app = calloc(1, sizeof(*app));
    app_default_options(&opt);
    snprintf(opt.port, sizeof(opt.port), "COM251");
    opt.no_csv = true;
    CHECK(app != NULL && app_init(app, &opt, 10000, err, sizeof(err)));
    if (app == NULL) return;
    CHECK(app->last_reconnect_try_ms == 10000u);
    app_poll(app, 10000 + HG_RECONNECT_INTERVAL_MS - 1);
    CHECK(app->last_reconnect_try_ms == 10000u);      /* too early */
    app_poll(app, 10000 + HG_RECONNECT_INTERVAL_MS);
    CHECK(app->last_reconnect_try_ms == 10000u + HG_RECONNECT_INTERVAL_MS);
    CHECK(data_manager_state(&app->data)->comm.reconnects == 0u);
    CHECK(data_manager_state(&app->data)->link == HG_LINK_DISCONNECTED);
    app_shutdown(app);

    /* --no-reconnect: never retried. */
    opt.reconnect = false;
    CHECK(app_init(app, &opt, 10000, err, sizeof(err)));
    app_poll(app, 10000 + 10u * HG_RECONNECT_INTERVAL_MS);
    CHECK(app->last_reconnect_try_ms == 10000u);
    app_shutdown(app);
    free(app);
}

/* Dashboard built from mock data: shows the values, n/a for missing ones,
 * and the firmware Mock-mode warning. */
static void test_dashboard_mock_data(void)
{
    static char text[16384];
    Application *app;
    DashboardView v;
    const char *full = "HG,5000,100,200,300,400,7,-9,95,85,1,6123,150,918,3700,100,370,"
                       "3700,LOW,ON,OFF,SOLAR,1,0\n";
    const char *missing = "HG,6000,NA,NA,NA,NA,NA,NA,NA,NA,0,NA,NA,NA,NA,NA,NA,"
                          "NA,NA,OFF,OFF,BATT,0,1\n";

    write_replay_file();
    app = replay_app(true);   /* any data source; we feed lines directly */
    if (app == NULL) { CHECK(app != NULL); return; }
    app_feed_bytes(app, (const uint8_t *)full, strlen(full), 1000000);

    memset(&v, 0, sizeof(v));
    v.state = data_manager_state(&app->data);
    v.history = data_manager_history(&app->data);
    v.energy = &app->energy; v.pid = &app->pid; v.baseline = &app->baseline;
    v.source_name = app->source_name; v.simulated = true; v.device_message = "";
    CHECK(dashboard_console_format(&v, text, sizeof(text), false) > 300u);
    CHECK(strstr(text, "FIRMWARE IN MOCK MODE") != NULL);   /* hw_enabled=0 */
    CHECK(strstr(text, "918") != NULL);                      /* solar mW */
    CHECK(strstr(text, "LOW") != NULL);                      /* battery band */
    CHECK(strstr(text, "SIMULATED DATA") != NULL);

    app_feed_bytes(app, (const uint8_t *)missing, strlen(missing), 1001000);
    CHECK(dashboard_console_format(&v, text, sizeof(text), false) > 300u);
    CHECK(strstr(text, "n/a") != NULL);                      /* not 0 */
    CHECK(strstr(text, "FIRMWARE IN MOCK MODE") == NULL);   /* hw_enabled=1 */
    CHECK(!v.state->latest.solar.valid);
    app_shutdown(app);
    free(app);
    remove(REPLAY_FILE);
}

void run_transport_tests(void)
{
    RUN(test_replay_options);
    RUN(test_replay_fast_whole_file);
    RUN(test_replay_paced_link_states);
    RUN(test_reconnect_timing);
    RUN(test_dashboard_mock_data);
}
