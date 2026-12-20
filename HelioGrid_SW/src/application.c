/**
 * @file    application.c
 * @brief   Application lifecycle, data pipeline and main loop.
 *
 * Error handling policy:
 *  - Wrong command-line options, an unreadable baseline file or an
 *    explicitly requested CSV file that cannot be created stop the program
 *    at start-up with a clear message (the user asked for something that
 *    cannot be done).
 *  - Problems while running (port missing or unplugged, bad lines, disk
 *    errors) never stop the program: they are counted, shown on the
 *    dashboard, and the program keeps going / keeps retrying. The Arduino
 *    does not depend on the PC, so the PC should not give up either.
 */
#include "application.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "dashboard.h"
#include "parser.h"
#include "platform.h"

#define SERIAL_CHUNK        512u  /* bytes read per ReadFile call   */
#define SIM_CHUNKS_PER_POLL 8     /* fragments taken per loop        */
#define LOOP_SLEEP_MS       10u

/* ======================================================================== */
/* Options                                                                   */
/* ======================================================================== */

void app_default_options(AppOptions *opt)
{
    memset(opt, 0, sizeof(*opt));
    snprintf(opt->port, sizeof(opt->port), "%s", HG_DEFAULT_PORT);
    opt->baud      = HG_DEFAULT_BAUD;
    opt->sim_seed  = 12345u;
    opt->sim_speed = 1.0;
    opt->reconnect = true;
}

void app_print_usage(FILE *out, const char *program)
{
    fprintf(out,
        "HelioGrid PC monitor\n\n"
        "Usage: %s [options]\n\n"
        "Data source:\n"
        "  --port COMn        serial port of the Arduino (default %s)\n"
        "  --baud N           baud rate (default %u)\n"
        "  --list-ports       show the COM ports on this PC and exit\n"
        "  --no-reconnect     do not reopen the port after it is lost\n"
        "  --sim              run with the built-in simulator (no Arduino)\n"
        "  --sim-ext          simulator sends the PROVISIONAL HGX format\n"
        "  --seed N           simulator random seed (default 12345)\n"
        "  --speed X          simulated seconds per real second (default 1);\n"
        "                     with --replay: telemetry lines per second\n"
        "  --replay PATH      read firmware output from a text file (a capture or\n"
        "                     the Simulator_and_Tests firmware simulator); the\n"
        "                     data is marked SIMULATED, never DEVICE\n"
        "  --fast             with --replay: no pacing, as fast as possible\n\n"
        "Output:\n"
        "  --csv PATH         sample log file (default data/heliogrid_<time>.csv)\n"
        "  --no-csv           do not write a CSV file\n"
        "  --baseline PATH    fixed-panel CSV to compare the tracked panel with\n"
        "  --gui              open the raylib window (heliogrid_gui.exe only)\n"
        "  --quiet            no dashboard, only a summary at the end\n"
        "  --duration S       stop after S seconds (default: run until 'q')\n"
        "  -h, --help         this text\n",
        program, HG_DEFAULT_PORT, (unsigned)HG_DEFAULT_BAUD);
}

/** Strict unsigned conversion for option values. */
static bool parse_uint(const char *text, uint32_t min, uint32_t max,
                       uint32_t *out)
{
    char *end = NULL;
    unsigned long long v;

    if (text == NULL || text[0] < '0' || text[0] > '9') {
        return false;
    }
    errno = 0;
    v = strtoull(text, &end, 10);
    if (errno != 0 || *end != '\0' || v < min || v > max) {
        return false;
    }
    *out = (uint32_t)v;
    return true;
}

static bool copy_text(char *dest, size_t size, const char *src)
{
    if (src == NULL || strlen(src) >= size) {
        return false;
    }
    memcpy(dest, src, strlen(src) + 1u);
    return true;
}

HgArgsResult app_parse_args(int argc, char **argv, AppOptions *opt,
                            char *error, size_t error_size)
{
    int i;

    for (i = 1; i < argc; ++i) {
        const char *a = argv[i];
        /* Options that need a value read argv[i+1]; check it exists. */
        const char *value = (i + 1 < argc) ? argv[i + 1] : NULL;
        bool used_value = false;
        bool ok = true;

        if (strcmp(a, "-h") == 0 || strcmp(a, "--help") == 0) {
            return HG_ARGS_HELP;
        } else if (strcmp(a, "--port") == 0) {
            ok = copy_text(opt->port, sizeof(opt->port), value);
            used_value = true;
        } else if (strcmp(a, "--baud") == 0) {
            ok = parse_uint(value, 300u, 2000000u, &opt->baud);
            used_value = true;
        } else if (strcmp(a, "--sim") == 0) {
            opt->simulate = true;
        } else if (strcmp(a, "--sim-ext") == 0) {
            opt->simulate = true;
            opt->sim_extended = true;
        } else if (strcmp(a, "--seed") == 0) {
            ok = parse_uint(value, 1u, 0xFFFFFFFFu, &opt->sim_seed);
            used_value = true;
        } else if (strcmp(a, "--speed") == 0) {
            uint32_t speed = 0;
            ok = parse_uint(value, 1u, 100u, &speed);
            opt->sim_speed = (double)speed;
            used_value = true;
        } else if (strcmp(a, "--csv") == 0) {
            ok = copy_text(opt->csv_path, sizeof(opt->csv_path), value);
            used_value = true;
        } else if (strcmp(a, "--no-csv") == 0) {
            opt->no_csv = true;
        } else if (strcmp(a, "--baseline") == 0) {
            ok = copy_text(opt->baseline_path, sizeof(opt->baseline_path), value);
            used_value = true;
        } else if (strcmp(a, "--gui") == 0) {
            opt->gui = true;
        } else if (strcmp(a, "--quiet") == 0) {
            opt->quiet = true;
        } else if (strcmp(a, "--duration") == 0) {
            ok = parse_uint(value, 1u, 30u * 24u * 3600u, &opt->duration_s);
            used_value = true;
        } else if (strcmp(a, "--list-ports") == 0) {
            opt->list_ports = true;
        } else if (strcmp(a, "--no-reconnect") == 0) {
            opt->reconnect = false;
        } else if (strcmp(a, "--replay") == 0) {
            ok = copy_text(opt->replay_path, sizeof(opt->replay_path), value);
            used_value = true;
        } else if (strcmp(a, "--fast") == 0) {
            opt->replay_fast = true;
        } else {
            snprintf(error, error_size, "unknown option: %s", a);
            return HG_ARGS_ERROR;
        }

        if (!ok) {
            snprintf(error, error_size, "missing or invalid value for %s", a);
            return HG_ARGS_ERROR;
        }
        if (used_value) {
            i++;  /* skip the value we just consumed */
        }
    }
    return HG_ARGS_OK;
}

/* ======================================================================== */
/* Lifecycle                                                                 */
/* ======================================================================== */

static void try_open_port(Application *app, uint64_t now_ms, bool is_retry)
{
    HgSerialResult r;

    app->last_reconnect_try_ms = now_ms;
    r = serial_open(&app->serial, app->options.port, app->options.baud);
    if (r == HG_SERIAL_OK) {
        if (is_retry) {
            data_manager_record_reconnect(&app->data);
        }
        /* Ask for the header so the field list can be checked even if the
         * Arduino did not reset when the port was opened. */
        app_send_command(app, HG_CMD_HEADER);
    } else {
        char msg[128];
        snprintf(msg, sizeof(msg), "%s: %s (Windows error %lu)",
                 app->options.port, serial_result_text(r),
                 (unsigned long)app->serial.last_os_error);
        snprintf(app->data.state.last_error, sizeof(app->data.state.last_error),
                 "%s", msg);
    }
}

bool app_init(Application *app, const AppOptions *opt, uint64_t now_ms,
              char *error, size_t error_size)
{
    char log_error[256];

    memset(app, 0, sizeof(*app));
    app->options  = *opt;
    app->start_ms = now_ms;

    /* A replayed file may come from a simulator: never label it DEVICE. */
    const bool replay = opt->replay_path[0] != '\0';
    const bool not_live = opt->simulate || replay;

    rx_buffer_init(&app->rx);
    line_assembler_init(&app->assembler);
    data_manager_init(&app->data, not_live);
    logger_init(&app->logger);
    energy_init(&app->energy);
    pid_init(&app->pid);
    serial_init(&app->serial);

    if (opt->baseline_path[0] != '\0' &&
        !energy_load_baseline(opt->baseline_path, &app->baseline, error,
                              error_size)) {
        return false;
    }

    if (replay) {
        const char *base = strrchr(opt->replay_path, '/');
        const char *base2 = strrchr(opt->replay_path, '\\');
        if (base2 != NULL && (base == NULL || base2 > base)) base = base2;
        base = (base != NULL) ? base + 1 : opt->replay_path;
        app->replay_file = fopen(opt->replay_path, "rb");
        if (app->replay_file == NULL) {
            snprintf(error, error_size, "cannot open replay file %s",
                     opt->replay_path);
            return false;
        }
        app->replay_next_ms = now_ms;
        snprintf(app->source_name, sizeof(app->source_name), "REPLAY %.38s",
                 base);
    } else if (opt->simulate) {
        simulator_init(&app->simulator, opt->sim_seed, opt->sim_extended,
                       opt->sim_speed);
        snprintf(app->source_name, sizeof(app->source_name), "SIMULATOR x%.0f%s",
                 opt->sim_speed, opt->sim_extended ? " HGX" : "");
    } else {
        snprintf(app->source_name, sizeof(app->source_name), "%s @ %lu",
                 opt->port, (unsigned long)opt->baud);
        try_open_port(app, now_ms, false);
    }

    if (!opt->no_csv) {
        char path[HG_PATH_MAX];
        const bool explicit_path = opt->csv_path[0] != '\0';
        if (explicit_path) {
            snprintf(path, sizeof(path), "%s", opt->csv_path);
        } else {
            logger_default_path(path, sizeof(path), now_ms, not_live);
        }
        if (!logger_open(&app->logger, path, not_live, log_error,
                         sizeof(log_error))) {
            if (explicit_path) {
                snprintf(error, error_size, "%s", log_error);
                serial_close(&app->serial);
                if (app->replay_file != NULL) {
                    fclose(app->replay_file);
                    app->replay_file = NULL;
                }
                return false;
            }
            snprintf(app->data.state.last_error,
                     sizeof(app->data.state.last_error), "CSV off: %.110s",
                     log_error);
        }
    }

    app->running = true;
    return true;
}

/* ======================================================================== */
/* Pipeline                                                                  */
/* ======================================================================== */

void app_process_line(Application *app, const char *line, uint64_t now_ms)
{
    const HgLineType type = protocol_classify_line(line);

    data_manager_record_line(&app->data, type);

    switch (type) {
    case HG_LINE_TELEMETRY_V1:
    case HG_LINE_TELEMETRY_V2: {
        TelemetrySample sample;
        const HgParseResult r = parser_parse_telemetry(line, &sample);
        if (r != HG_PARSE_OK) {
            /* The sample variable is left untouched by the parser on error,
             * and we never pass it on: the last good state stays intact. */
            data_manager_record_reject(&app->data, r);
            break;
        }
        sample.host_time_ms = now_ms;
        data_manager_accept_sample(&app->data, &sample);  /* completes it */
        logger_write_sample(&app->logger, &sample);
        energy_update(&app->energy, &sample);
        pid_update(&app->pid, &sample);
        break;
    }
    case HG_LINE_HEADER:
        data_manager_record_header(&app->data, protocol_header_matches(line));
        break;
    case HG_LINE_COMMENT:
    case HG_LINE_PONG:
    case HG_LINE_DEVICE_ERROR:
    case HG_LINE_UNKNOWN:
        snprintf(app->device_message, sizeof(app->device_message), "%s", line);
        break;
    case HG_LINE_EMPTY:
        break;
    }
}

void app_feed_bytes(Application *app, const uint8_t *data, size_t length,
                    uint64_t now_ms)
{
    const uint32_t lost_before = app->rx.overflow_bytes;
    uint8_t byte;

    data_manager_record_bytes(&app->data, length);
    rx_buffer_write(&app->rx, data, length);
    if (app->rx.overflow_bytes != lost_before) {
        data_manager_record_overflow(&app->data,
                                     app->rx.overflow_bytes - lost_before, 0);
    }

    /* Drain everything: one read may hold several lines, or only part of
     * one. The assembler keeps a partial line until its '\n' arrives. */
    while (rx_buffer_read_byte(&app->rx, &byte)) {
        const HgAssembleResult r = line_assembler_feed(&app->assembler, byte);
        if (r == HG_ASM_LINE_READY) {
            app_process_line(app, app->assembler.line, now_ms);
        } else if (r == HG_ASM_LINE_TOO_LONG) {
            data_manager_record_overflow(&app->data, 0, 1);
        }
    }
}

bool app_send_command(Application *app, HgCommand command)
{
    char   text[16];
    size_t len = protocol_format_command(command, text, sizeof(text));

    if (len == 0u) {
        return false;
    }
    if (app->options.replay_path[0] != '\0') {
        return false;  /* a file cannot answer commands */
    }
    if (app->options.simulate) {
        simulator_write(&app->simulator, (const uint8_t *)text, len);
        return true;
    }
    if (serial_write(&app->serial, (const uint8_t *)text, len) != HG_SERIAL_OK) {
        data_manager_record_serial_error(&app->data, "write failed");
        return false;
    }
    return true;
}

/** Replay: feeds the file line by line. Telemetry lines are paced at
 *  sim_speed lines per second (like the real 1 line/s), other lines
 *  (comments, header) go out at once. With --fast everything is fed
 *  immediately. Reaching the end of the file behaves like a cable that
 *  was unplugged: the link becomes DISCONNECTED. */
static bool replay_poll(Application *app, uint64_t now_ms)
{
    char line[SERIAL_CHUNK];
    int  k;

    if (app->replay_file == NULL) {
        return false;
    }
    for (k = 0; k < 64; ++k) {               /* bounded work per loop */
        size_t len;
        if (!app->options.replay_fast && now_ms < app->replay_next_ms) {
            break;
        }
        if (fgets(line, (int)sizeof(line), app->replay_file) == NULL) {
            fclose(app->replay_file);
            app->replay_file = NULL;
            app->replay_eof  = true;
            return false;
        }
        len = strlen(line);
        app_feed_bytes(app, (const uint8_t *)line, len, now_ms);
        if (strncmp(line, "HG", 2) == 0) {
            const double speed = app->options.sim_speed > 0.0 ? app->options.sim_speed : 1.0;
            app->replay_next_ms = now_ms + (uint64_t)(1000.0 / speed);
        }
    }
    return true;
}

void app_poll(Application *app, uint64_t now_ms)
{
    uint8_t chunk[SERIAL_CHUNK];
    bool    port_open;

    if (app->options.replay_path[0] != '\0') {
        port_open = replay_poll(app, now_ms);
    } else if (app->options.simulate) {
        int k;
        for (k = 0; k < SIM_CHUNKS_PER_POLL; ++k) {
            const size_t n = simulator_poll(&app->simulator, now_ms, chunk,
                                            sizeof(chunk));
            if (n == 0u) {
                break;
            }
            app_feed_bytes(app, chunk, n, now_ms);
        }
        port_open = true;
    } else {
        if (serial_is_open(&app->serial)) {
            int k;
            for (k = 0; k < 16; ++k) {   /* bounded: never loop forever */
                size_t n = 0;
                const HgSerialResult r = serial_read(&app->serial, chunk,
                                                     sizeof(chunk), &n);
                if (r != HG_SERIAL_OK) {
                    data_manager_record_serial_error(&app->data,
                        "connection lost (cable unplugged?)");
                    line_assembler_init(&app->assembler); /* drop half line */
                    break;
                }
                if (n == 0u) {
                    break;
                }
                app_feed_bytes(app, chunk, n, now_ms);
            }
        } else if (app->options.reconnect &&
                   now_ms - app->last_reconnect_try_ms >= HG_RECONNECT_INTERVAL_MS) {
            try_open_port(app, now_ms, true);
        }
        port_open = serial_is_open(&app->serial);
    }
    data_manager_update_link(&app->data, port_open, now_ms);
}

/* ======================================================================== */
/* Main loop                                                                 */
/* ======================================================================== */

static void fill_view(const Application *app, DashboardView *v, uint64_t now_ms)
{
    memset(v, 0, sizeof(*v));
    v->state          = data_manager_state(&app->data);
    v->history        = data_manager_history(&app->data);
    v->energy         = &app->energy;
    v->pid            = &app->pid;
    v->baseline       = &app->baseline;
    v->source_name    = app->source_name;
    v->simulated      = app->options.simulate;
    v->logging        = app->logger.is_open;
    v->csv_path       = app->logger.path;
    v->csv_rows       = app->logger.rows_written;
    v->run_time_ms    = now_ms - app->start_ms;
    v->device_message = app->device_message;
}

static void handle_key(Application *app, int key)
{
    switch (key) {
    case 'q': case 'Q': case 27 /* Esc */:
        app->running = false;
        break;
    case 'p': case 'P': app_send_command(app, HG_CMD_PING);   break;
    case 's': case 'S': app_send_command(app, HG_CMD_STATUS); break;
    case 'h': case 'H': app_send_command(app, HG_CMD_HEADER); break;
    default: break;
    }
}

int app_run(Application *app)
{
    DashboardView view;

    if (app->options.gui) {
        if (dashboard_gui_available() && dashboard_gui_open(1280, 800)) {
            app->gui_active = true;
        } else {
            fprintf(stderr, "Graphical dashboard not available in this build "
                            "(use heliogrid_gui.exe, built with: make gui). Using the console.\n");
        }
    }
    if (!app->options.quiet && !app->gui_active) {
        platform_console_init();
        dashboard_console_begin();
        app->console_active = true;
    }

    while (app->running) {
        const uint64_t now = platform_time_ms();
        int key;

        app_poll(app, now);

        key = app->gui_active ? dashboard_gui_poll_key() : platform_poll_key();
        if (key >= 0) {
            handle_key(app, key);
        }

        if (app->gui_active) {
            fill_view(app, &view, now);
            if (!dashboard_gui_render(&view)) {   /* paced by the GPU/vsync */
                app->running = false;
            }
        } else {
            if (app->console_active &&
                now - app->last_render_ms >= HG_CONSOLE_REFRESH_MS) {
                fill_view(app, &view, now);
                dashboard_console_render(&view);
                app->last_render_ms = now;
            }
            platform_sleep_ms(LOOP_SLEEP_MS);  /* do not burn 100 % CPU */
        }

        if (app->replay_eof && (app->options.quiet || app->options.replay_fast)) {
            app->running = false;   /* scripted replay: stop at end of file */
        }

        if (app->options.duration_s > 0u &&
            now - app->start_ms >= (uint64_t)app->options.duration_s * 1000u) {
            app->running = false;
        }
    }
    return 0;
}

/** Builds "<name>_summary.csv" from "<name>.csv". */
static void summary_path(const char *csv, char *out, size_t size)
{
    const size_t len = strlen(csv);
    if (len > 4u && strcmp(csv + len - 4u, ".csv") == 0) {
        snprintf(out, size, "%.*s_summary.csv", (int)(len - 4u), csv);
    } else {
        snprintf(out, size, "%s_summary.csv", csv);
    }
}

static void write_summary(Application *app)
{
    const EnergyStatistics *e = &app->energy;
    const PIDAxisStatistics *h = &app->pid.horizontal;
    const PIDAxisStatistics *v = &app->pid.vertical;
    const PanelComparison c = energy_compare(e, &app->baseline);
    const SystemState *st = data_manager_state(&app->data);
    char path[HG_PATH_MAX + 16];
    const SummaryRow rows[] = {
        {"valid_samples", (double)st->comm.lines_telemetry, "count", true},
        {"rejected_lines", (double)st->comm.lines_rejected, "count", true},
        {"device_restarts", (double)st->device_restarts, "count", true},
        {"solar_avg_power", energy_avg_power_mW(&e->solar), "mW", e->solar.samples > 0u},
        {"solar_max_power", e->solar.max_mW, "mW", e->solar.samples > 0u},
        {"solar_energy", e->solar.energy_mWh, "mWh", true},
        {"load_avg_power", energy_avg_power_mW(&e->load), "mW", e->load.samples > 0u},
        {"load_max_power", e->load.max_mW, "mW", e->load.samples > 0u},
        {"load_energy", e->load.energy_mWh, "mWh", true},
        {"energy_balance", energy_balance_mWh(e), "mWh", true},
        {"observed_time", (double)e->observed_ms, "ms", true},
        {"critical_load_on_time", (double)e->critical_on_ms, "ms", true},
        {"secondary_load_on_time", (double)e->secondary_on_ms, "ms", true},
        {"solar_source_time", (double)e->solar_source_ms, "ms", true},
        {"battery_source_time", (double)e->battery_source_ms, "ms", true},
        {"source_switches", (double)e->source_switches, "count", true},
        {"tracked_mean_solar_power", c.tracked_mean_mW, "mW", c.available},
        {"baseline_mean_solar_power", c.baseline_mean_mW, "mW", c.available},
        {"tracking_gain", c.gain_pct, "%", c.available},
        {"h_mean_error", pid_mean_error(h), "%", h->samples > 0u},
        {"h_mae", pid_mae(h), "%", h->samples > 0u},
        {"h_rmse", pid_rmse(h), "%", h->samples > 0u},
        {"h_max_abs_error", h->max_abs_error, "%", h->samples > 0u},
        {"h_deadzone_fraction", pid_deadzone_fraction(h) * 100.0, "%", h->observed_ms > 0u},
        {"h_mean_settling_time", pid_mean_settle_ms(h), "ms", h->settle_events > 0u},
        {"h_command_travel", h->command_travel_deg, "deg", true},
        {"v_mean_error", pid_mean_error(v), "%", v->samples > 0u},
        {"v_mae", pid_mae(v), "%", v->samples > 0u},
        {"v_rmse", pid_rmse(v), "%", v->samples > 0u},
        {"v_max_abs_error", v->max_abs_error, "%", v->samples > 0u},
        {"v_deadzone_fraction", pid_deadzone_fraction(v) * 100.0, "%", v->observed_ms > 0u},
        {"v_mean_settling_time", pid_mean_settle_ms(v), "ms", v->settle_events > 0u},
        {"v_command_travel", v->command_travel_deg, "deg", true},
    };

    if (!app->logger.is_open && app->logger.path[0] == '\0') {
        return;
    }
    summary_path(app->logger.path, path, sizeof(path));
    if (logger_write_summary(path, rows, sizeof(rows) / sizeof(rows[0]),
                             app->options.simulate || app->options.replay_path[0] != '\0')) {
        printf("Summary written to %s\n", path);
    } else {
        printf("Could not write summary file %s\n", path);
    }
}

void app_shutdown(Application *app)
{
    const SystemState *st = data_manager_state(&app->data);

    if (app->console_active) {
        dashboard_console_end();
        app->console_active = false;
    }
    if (app->gui_active) {
        dashboard_gui_close();
        app->gui_active = false;
    }
    serial_close(&app->serial);
    if (app->replay_file != NULL) {
        fclose(app->replay_file);
        app->replay_file = NULL;
    }

    printf("\nHelioGrid session %s\n",
           app->options.replay_path[0] != '\0' ? "(REPLAY, marked SIMULATED)"
           : app->options.simulate ? "(SIMULATED)" : "");
    printf("  valid samples %lu, rejected lines %lu, device restarts %lu\n",
           (unsigned long)st->comm.lines_telemetry,
           (unsigned long)st->comm.lines_rejected,
           (unsigned long)st->device_restarts);
    printf("  solar energy %.3f mWh, load energy %.3f mWh, balance %+.3f mWh\n",
           app->energy.solar.energy_mWh, app->energy.load.energy_mWh,
           energy_balance_mWh(&app->energy));
    if (st->last_error[0] != '\0') {
        printf("  last error: %s\n", st->last_error);
    }

    if (app->logger.is_open) {
        printf("  CSV: %s (%lu rows, %lu write errors)\n", app->logger.path,
               (unsigned long)app->logger.rows_written,
               (unsigned long)app->logger.write_errors);
        logger_close(&app->logger);
        write_summary(app);
    }
}
