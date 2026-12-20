/**
 * @file    application.h
 * @brief   Application Layer: lifecycle and coordination of all modules.
 *
 * One loop iteration (app_poll):
 *
 *   serial port  ─┐
 *   replay file  ─┤  (recorded or simulated firmware output, --replay)
 *                 ├─> ReceiveBuffer ─> LineAssembler ─> protocol (classify)
 *   simulator   ──┘                                      │
 *                                           telemetry? ─> parser
 *                                                         │ valid only
 *                     DataManager (state + history) <─────┘
 *                         │
 *                         ├─> CsvLogger
 *                         ├─> energy analysis
 *                         └─> PID analysis
 *   dashboard (console or raylib) reads all of the above, about 2x per s
 *
 * Nothing in the loop waits for data: serial reads return immediately, so
 * the program stays responsive (keys, window) even with no Arduino.
 *
 * Ownership: main() allocates ONE Application (about 100 kB, mostly the
 * history buffer) on the heap with calloc, and frees it after
 * app_shutdown(). Every module's data lives inside this struct, so there
 * are no global variables and only that single allocation.
 */
#ifndef HG_APPLICATION_H
#define HG_APPLICATION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "buffer.h"
#include "config.h"
#include "data_manager.h"
#include "energy_analysis.h"
#include "logger.h"
#include "pid_analysis.h"
#include "protocol.h"
#include "serial.h"
#include "simulator.h"

typedef struct {
    char     port[HG_PORT_NAME_MAX];
    uint32_t baud;
    bool     simulate;
    bool     sim_extended;          /* simulator sends provisional HGX lines */
    uint32_t sim_seed;
    double   sim_speed;             /* simulated seconds per real second     */
    char     csv_path[HG_PATH_MAX]; /* empty = automatic name in data/       */
    bool     no_csv;
    char     baseline_path[HG_PATH_MAX];
    bool     gui;
    bool     quiet;                 /* no dashboard (scripts, tests)         */
    uint32_t duration_s;            /* 0 = run until the user quits          */
    bool     list_ports;
    bool     reconnect;             /* reopen the port after it is lost      */
    char     replay_path[HG_PATH_MAX]; /* --replay: read firmware output
                                          from this file instead of a port */
    bool     replay_fast;           /* --fast: replay without pacing         */
} AppOptions;

typedef enum {
    HG_ARGS_OK = 0,
    HG_ARGS_HELP,
    HG_ARGS_ERROR
} HgArgsResult;

typedef struct {
    AppOptions       options;
    SerialConnection serial;
    Simulator        simulator;
    ReceiveBuffer    rx;
    LineAssembler    assembler;
    DataManager      data;
    CsvLogger        logger;
    EnergyStatistics energy;
    PIDStatistics    pid;
    BaselineStats    baseline;

    bool     running;
    bool     gui_active;
    bool     console_active;
    uint64_t start_ms;
    uint64_t last_reconnect_try_ms;
    uint64_t last_render_ms;
    FILE    *replay_file;           /* open while replaying, else NULL       */
    bool     replay_eof;            /* the whole file has been fed           */
    uint64_t replay_next_ms;        /* when the next telemetry line is due   */
    char     source_name[48];
    char     device_message[HG_LINE_MAX + 1];
} Application;

void         app_default_options(AppOptions *opt);
HgArgsResult app_parse_args(int argc, char **argv, AppOptions *opt,
                            char *error, size_t error_size);
void         app_print_usage(FILE *out, const char *program);

/** Initialises every module and opens the data source and the CSV file.
 *  A missing serial port is NOT fatal (the app keeps retrying); a broken
 *  option or baseline file is. @return false with a message in error. */
bool app_init(Application *app, const AppOptions *opt, uint64_t now_ms,
              char *error, size_t error_size);

/** Pushes received bytes through the whole pipeline (used for both the
 *  serial port and the simulator, and directly by the tests). */
void app_feed_bytes(Application *app, const uint8_t *data, size_t length,
                    uint64_t now_ms);

/** Handles one complete line (classify, parse, store, log, analyse). */
void app_process_line(Application *app, const char *line, uint64_t now_ms);

/** One loop iteration without the dashboard: acquire and process. */
void app_poll(Application *app, uint64_t now_ms);

/** Sends a command to the Arduino (or to the simulator). */
bool app_send_command(Application *app, HgCommand command);

/** Main loop until 'q', window closed, or --duration. @return exit code. */
int  app_run(Application *app);

/** Closes the port, CSV file and window; writes the summary file. */
void app_shutdown(Application *app);

#endif /* HG_APPLICATION_H */
