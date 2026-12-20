/**
 * @file    dashboard.h
 * @brief   Presentation Layer: console dashboard and optional raylib window.
 *
 * The dashboard only READS data. The application fills a DashboardView
 * with const pointers to its modules' data and passes it in; the dashboard
 * never changes system state. Both front-ends draw the same view.
 *
 * The console dashboard is always built. The graphical one is built only
 * when compiled with -DHG_WITH_RAYLIB (make GUI=1); otherwise the gui
 * functions below exist but report "not available".
 */
#ifndef HG_DASHBOARD_H
#define HG_DASHBOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "buffer.h"
#include "energy_analysis.h"
#include "pid_analysis.h"
#include "system_state.h"

typedef struct {
    const SystemState      *state;
    const HistoryBuffer    *history;
    const EnergyStatistics *energy;
    const PIDStatistics    *pid;
    const BaselineStats    *baseline;
    const char *source_name;      /* "COM3 @ 115200" or "SIMULATOR"      */
    bool        simulated;
    bool        logging;
    const char *csv_path;
    uint32_t    csv_rows;
    uint64_t    run_time_ms;      /* since the program started           */
    const char *device_message;   /* last comment / PONG / ERR line      */
} DashboardView;

/** Prepares the console (colours, hidden cursor). */
void dashboard_console_begin(void);

/** Redraws the whole console dashboard in place. */
void dashboard_console_render(const DashboardView *view);

/** Restores the cursor and moves below the dashboard. */
void dashboard_console_end(void);

/** Builds the console text into out (used by render and by the tests).
 *  @return number of characters written. */
size_t dashboard_console_format(const DashboardView *view, char *out,
                                size_t capacity, bool use_colour);

/* ---- optional raylib window ---- */
bool dashboard_gui_available(void);
bool dashboard_gui_open(int width, int height);
/** Draws one frame. @return false when the user closed the window. */
bool dashboard_gui_render(const DashboardView *view);
void dashboard_gui_close(void);
/** @return p, s, h or q when that key was pressed in the window, else -1. */
int  dashboard_gui_poll_key(void);

#endif /* HG_DASHBOARD_H */
