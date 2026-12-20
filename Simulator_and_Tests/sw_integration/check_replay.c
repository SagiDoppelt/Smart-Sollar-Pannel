/**
 * @file    check_replay.c
 * @brief   Software integration test: firmware-simulator output -> the PC
 *          application's full pipeline -> checks against what was sent.
 *
 * Flow tested (no hardware):
 *   fw_sim (REAL firmware Telemetry)  -> <scenario>_telemetry.txt
 *   -> app replay transport -> ReceiveBuffer -> LineAssembler -> protocol
 *   -> parser -> DataManager -> CsvLogger / energy / PID -> dashboard text
 *
 * For every scenario the simulator wrote <name>_expected.txt (how many good
 * lines it delivered, how many it corrupted, restarts, true solar energy).
 * This program replays the file through the PC application (C code, the
 * same functions heliogrid.exe uses) and compares.
 *
 * Usage: check_replay <results/sim folder> <scenario> [<scenario> ...]
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "application.h"
#include "dashboard.h"

typedef struct {
    int    telemetry_lines, corrupted_lines, dropped_lines, restarts, headers;
    double solar_energy_mWh, duration_s;
} Expected;

static int g_fail = 0;

static void report(const char *scn, int ok, const char *what)
{
    printf("        [%s] %s\n", ok ? "ok" : "FAIL", what);
    if (!ok) {
        g_fail++;
        (void)scn;
    }
}

static int read_expected(const char *path, Expected *e)
{
    char key[64];
    double v;
    FILE *f = fopen(path, "r");
    if (f == NULL) return 0;
    memset(e, 0, sizeof(*e));
    while (fscanf(f, "%63s %lf", key, &v) == 2) {
        if (strcmp(key, "telemetry_lines") == 0) e->telemetry_lines = (int)v;
        else if (strcmp(key, "corrupted_lines") == 0) e->corrupted_lines = (int)v;
        else if (strcmp(key, "dropped_lines") == 0) e->dropped_lines = (int)v;
        else if (strcmp(key, "restarts") == 0) e->restarts = (int)v;
        else if (strcmp(key, "headers") == 0) e->headers = (int)v;
        else if (strcmp(key, "solar_energy_mWh") == 0) e->solar_energy_mWh = v;
        else if (strcmp(key, "duration_s") == 0) e->duration_s = v;
    }
    fclose(f);
    return 1;
}

static int scenario_has_clean_energy(const char *name)
{
    /* Energy can only be compared with the truth when the PC saw every
     * sample: no lost lines, no restart, no missing solar sensor. */
    return strcmp(name, "comm_loss") != 0 && strcmp(name, "bad_telemetry") != 0 &&
           strcmp(name, "sensor_failure") != 0;
}

static int check_scenario(const char *dir, const char *name)
{
    char path[HG_PATH_MAX], csv[HG_PATH_MAX], err[256];
    Expected e;
    AppOptions opt;
    Application *app;
    const SystemState *st;
    uint64_t now = 1000000;
    int fails_before = g_fail;
    char msg[256];

    snprintf(path, sizeof(path), "%s/%s_expected.txt", dir, name);
    if (!read_expected(path, &e)) {
        printf("  INT %-17s FAIL | missing %s (run fw_sim first)\n", name, path);
        g_fail++;
        return 0;
    }

    app_default_options(&opt);
    snprintf(opt.replay_path, sizeof(opt.replay_path), "%s/%s_telemetry.txt", dir, name);
    snprintf(csv, sizeof(csv), "%s/%s_pc.csv", dir, name);
    snprintf(opt.csv_path, sizeof(opt.csv_path), "%s", csv);
    opt.replay_fast = true;
    opt.quiet = true;
    remove(csv);

    app = calloc(1, sizeof(*app));
    if (app == NULL || !app_init(app, &opt, now, err, sizeof(err))) {
        printf("  INT %-17s FAIL | app_init: %s\n", name, err);
        free(app);
        g_fail++;
        return 0;
    }
    while (!app->replay_eof && now < 1000000 + 100000000ull) {
        app_poll(app, now);
        now += 10;
    }
    st = data_manager_state(&app->data);

    printf("  INT %-17s\n", name);
    snprintf(msg, sizeof(msg), "accepted samples %u == good lines sent %d",
             (unsigned)st->comm.lines_telemetry, e.telemetry_lines);
    report(name, (int)st->comm.lines_telemetry == e.telemetry_lines, msg);
    snprintf(msg, sizeof(msg), "rejected lines %u == corrupted lines sent %d",
             (unsigned)st->comm.lines_rejected, e.corrupted_lines);
    report(name, (int)st->comm.lines_rejected == e.corrupted_lines, msg);
    report(name, st->header_seen && st->header_matches, "firmware header seen and matches PC field list");
    snprintf(msg, sizeof(msg), "device restarts detected %u == %d",
             (unsigned)st->device_restarts, e.restarts);
    report(name, (int)st->device_restarts == e.restarts, msg);
    if (e.dropped_lines > 0) {
        snprintf(msg, sizeof(msg), "communication gap detected (gaps = %u)", (unsigned)st->gaps);
        report(name, st->gaps >= 1u, msg);
    }
    report(name, st->link == HG_LINK_DISCONNECTED, "end of data -> link DISCONNECTED");
    report(name, st->has_sample && (st->latest.status_flags & HG_STATUS_FW_MOCK) != 0,
           "samples flagged: firmware in Mock mode (hw_enabled = 0)");
    report(name, st->simulated, "session marked SIMULATED (never DEVICE)");
    snprintf(msg, sizeof(msg), "CSV rows %u == accepted samples", (unsigned)app->logger.rows_written);
    report(name, app->logger.rows_written == st->comm.lines_telemetry && app->logger.write_errors == 0u, msg);

    if (scenario_has_clean_energy(name)) {
        const double pc = app->energy.solar.energy_mWh;
        const double tol = 0.03 * e.solar_energy_mWh + 2.0 * 1500.0 / 3600.0;
        snprintf(msg, sizeof(msg), "PC solar energy %.2f mWh vs simulator truth %.2f mWh (tol %.2f)",
                 pc, e.solar_energy_mWh, tol);
        report(name, fabs(pc - e.solar_energy_mWh) <= tol, msg);
    } else {
        snprintf(msg, sizeof(msg), "PC solar energy %.2f mWh <= truth %.2f (gaps not integrated)",
                 app->energy.solar.energy_mWh, e.solar_energy_mWh);
        report(name, app->energy.solar.energy_mWh <= e.solar_energy_mWh + 0.01, msg);
    }

    {   /* dashboard updated from the replayed data */
        static char text[16384];
        DashboardView v;
        memset(&v, 0, sizeof(v));
        v.state = st; v.history = data_manager_history(&app->data);
        v.energy = &app->energy; v.pid = &app->pid; v.baseline = &app->baseline;
        v.source_name = app->source_name; v.simulated = true; v.device_message = app->device_message;
        v.csv_path = csv; v.logging = true; v.csv_rows = app->logger.rows_written;
        report(name, dashboard_console_format(&v, text, sizeof(text), false) > 300u &&
                     strstr(text, "SIMULATED DATA") != NULL,
               "dashboard text built from the data");
    }

    app_shutdown(app);   /* closes CSV, writes <name>_pc_summary.csv */
    free(app);
    return g_fail == fails_before;
}

int main(int argc, char **argv)
{
    int i, passed = 0, total = 0;
    if (argc < 3) {
        printf("usage: check_replay <results/sim folder> <scenario> [...]\n");
        return 2;
    }
    printf("Software integration: firmware-simulator telemetry -> PC pipeline\n\n");
    for (i = 2; i < argc; ++i) {
        total++;
        if (check_scenario(argv[1], argv[i])) passed++;
    }
    printf("\nIntegration scenarios: %d run, %d passed, %d failed checks\n",
           total, passed, g_fail);
    return g_fail == 0 ? 0 : 1;
}
