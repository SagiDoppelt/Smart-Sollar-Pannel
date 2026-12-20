/**
 * @file    dashboard_gui.c
 * @brief   Optional graphical dashboard using raylib (build: make gui).
 *
 * Only compiled with -DHG_WITH_RAYLIB. raylib is "immediate mode": every
 * frame the whole window is drawn again from the current data, so the
 * window holds no copy of the data and needs no update logic.
 *
 * Frame rate is limited to 30 frames/s; EndDrawing() waits for the next
 * frame, which also paces the application's main loop.
 */
#ifdef HG_WITH_RAYLIB

#include "dashboard.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "raylib.h"

#include "config.h"
#include "data_manager.h"
#include "protocol.h"

/* ---- colour palette: dark engineering theme ---- */
#define COL_BG       (Color){ 18,  20,  24, 255}
#define COL_PANEL    (Color){ 30,  33,  40, 255}
#define COL_BORDER   (Color){ 55,  60,  70, 255}
#define COL_TEXT     (Color){220, 223, 228, 255}
#define COL_DIM      (Color){140, 146, 156, 255}
#define COL_SOLAR    (Color){255, 190,  40, 255}
#define COL_LOAD     (Color){ 90, 170, 255, 255}
#define COL_H        (Color){ 90, 220, 140, 255}
#define COL_V        (Color){230, 110, 200, 255}
#define COL_OK       (Color){ 70, 200, 110, 255}
#define COL_WARN     (Color){240, 180,  50, 255}
#define COL_BAD      (Color){230,  70,  70, 255}
#define COL_SIM      (Color){200,  90, 230, 255}

#define FONT_S 16
#define FONT_M 20
#define FONT_L 28

static bool g_open = false;  /* the window exists (raylib itself is global) */

bool dashboard_gui_available(void) { return true; }

bool dashboard_gui_open(int width, int height)
{
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
    SetTraceLogLevel(LOG_WARNING);
    InitWindow(width, height, "HelioGrid Monitor");
    if (!IsWindowReady()) {
        return false;
    }
    SetTargetFPS(30);
    g_open = true;
    return true;
}

void dashboard_gui_close(void)
{
    if (g_open) {
        CloseWindow();
        g_open = false;
    }
}

int dashboard_gui_poll_key(void)
{
    if (!g_open) return -1;
    if (IsKeyPressed(KEY_P)) return 'p';
    if (IsKeyPressed(KEY_S)) return 's';
    if (IsKeyPressed(KEY_H)) return 'h';
    if (IsKeyPressed(KEY_Q)) return 'q';
    return -1;
}

/* ------------------------------------------------------------------------ */
/* Small drawing helpers                                                     */
/* ------------------------------------------------------------------------ */
static void panel(int x, int y, int w, int h, const char *title)
{
    DrawRectangle(x, y, w, h, COL_PANEL);
    DrawRectangleLines(x, y, w, h, COL_BORDER);
    DrawText(title, x + 12, y + 8, FONT_S, COL_DIM);
}

static void label_value(int x, int y, const char *label, const char *value,
                        Color value_colour)
{
    DrawText(label, x, y, FONT_S, COL_DIM);
    DrawText(value, x + 160, y, FONT_S, value_colour);
}

static void lamp(int x, int y, const char *name, HgSwitchState state)
{
    const Color c = state == HG_SWITCH_ON ? COL_OK
                  : state == HG_SWITCH_OFF ? COL_BORDER : COL_WARN;
    DrawCircle(x + 8, y + 8, 8, c);
    DrawText(name, x + 24, y, FONT_S, COL_TEXT);
}

static void fmt_duration(char *out, size_t size, uint64_t ms)
{
    const uint64_t s = ms / 1000u;
    snprintf(out, size, "%um%02us", (unsigned)(s / 60u), (unsigned)(s % 60u));
}

/* ------------------------------------------------------------------------ */
/* Line graph of the history                                                 */
/* ------------------------------------------------------------------------ */
typedef bool (*ValueGetter)(const TelemetrySample *s, double *v);

static bool get_solar(const TelemetrySample *s, double *v) { *v = s->solar.power_mW; return s->solar.valid; }
static bool get_load(const TelemetrySample *s, double *v)  { *v = s->load.power_mW;  return s->load.valid; }
static bool get_h(const TelemetrySample *s, double *v) { *v = s->horizontal.pid.error_pct; return s->horizontal.pid.error_valid; }
static bool get_v(const TelemetrySample *s, double *v) { *v = s->vertical.pid.error_pct;   return s->vertical.pid.error_valid; }

/** Draws one series. A missing value breaks the line (no fake points). */
static void plot_series(const HistoryBuffer *h, ValueGetter get, Color colour,
                        Rectangle area, double lo, double hi)
{
    const size_t n = history_count(h);
    const size_t points = n < 300u ? n : 300u;  /* last 5 minutes */
    const size_t first = n - points;
    bool have_prev = false;
    Vector2 prev = {0, 0};
    size_t i;

    for (i = 0; i < points; ++i) {
        const TelemetrySample *s = history_get(h, first + i);
        double v;
        if (s == NULL || !get(s, &v)) {
            have_prev = false;
            continue;
        }
        {
            const float x = area.x + area.width * (float)i / 299.0f;
            const double t = (v - lo) / (hi - lo);
            const float y = area.y + area.height * (float)(1.0 - (t < 0 ? 0 : (t > 1 ? 1 : t)));
            const Vector2 p = {x, y};
            if (have_prev) {
                DrawLineEx(prev, p, 2.0f, colour);
            }
            prev = p;
            have_prev = true;
        }
    }
}

static double series_peak(const HistoryBuffer *h, ValueGetter get)
{
    double peak = 0.0, v;
    size_t i;
    for (i = 0; i < history_count(h); ++i) {
        const TelemetrySample *s = history_get(h, i);
        if (s != NULL && get(s, &v) && fabs(v) > peak) peak = fabs(v);
    }
    return peak;
}

static void graph_frame(Rectangle a, double lo, double hi, const char *unit)
{
    int k;
    for (k = 0; k <= 4; ++k) {
        const float y = a.y + a.height * (float)k / 4.0f;
        const double value = hi - (hi - lo) * k / 4.0;
        DrawLine((int)a.x, (int)y, (int)(a.x + a.width), (int)y, COL_BORDER);
        DrawText(TextFormat("%.0f %s", value, unit), (int)a.x - 78, (int)y - 7, 14, COL_DIM);
    }
    DrawText("-5 min", (int)a.x, (int)(a.y + a.height + 6), 14, COL_DIM);
    DrawText("now", (int)(a.x + a.width - 26), (int)(a.y + a.height + 6), 14, COL_DIM);
}

/* ------------------------------------------------------------------------ */
/* Frame                                                                     */
/* ------------------------------------------------------------------------ */
bool dashboard_gui_render(const DashboardView *v)
{
    const SystemState *st = v->state;
    const TelemetrySample *s = &st->latest;
    const bool have = st->has_sample;
    const int W = GetScreenWidth();
    const int H = GetScreenHeight();
    const int left_w = 470;
    char a[64], b[64];
    Color link_colour;
    PanelComparison cmp;
    int y;

    if (!g_open || WindowShouldClose()) {
        return false;
    }

    BeginDrawing();
    ClearBackground(COL_BG);

    /* ---- top bar ---- */
    DrawRectangle(0, 0, W, 56, COL_PANEL);
    DrawText("HelioGrid Monitor", 16, 14, FONT_L, COL_TEXT);
    if (v->simulated) {
        const char *t = "SIMULATED DATA";
        DrawRectangle(290, 12, MeasureText(t, FONT_M) + 20, 32, COL_SIM);
        DrawText(t, 300, 18, FONT_M, COL_BG);
    }
    switch (st->link) {
    case HG_LINK_ONLINE: link_colour = COL_OK; break;
    case HG_LINK_STALE:  link_colour = COL_WARN; break;
    default:             link_colour = COL_BAD; break;
    }
    DrawCircle(W - 460, 28, 9, link_colour);
    DrawText(data_manager_link_text(st->link), W - 442, 18, FONT_M, link_colour);
    fmt_duration(a, sizeof(a), v->run_time_ms);
    DrawText(TextFormat("%s   run %s", v->source_name, a), W - 250, 20, FONT_S, COL_DIM);

    /* ---- left column ---- */
    y = 68;
    panel(12, y, left_w, 128, "POWER (measured)");
    if (have && s->solar.valid) {
        snprintf(a, sizeof(a), "%.0f mW", s->solar.power_mW);
        snprintf(b, sizeof(b), "%.2f V  %.0f mA", s->solar.voltage_V, s->solar.current_mA);
    } else {
        snprintf(a, sizeof(a), "n/a"); snprintf(b, sizeof(b), "measurement missing");
    }
    DrawText("Solar", 28, y + 34, FONT_M, COL_SOLAR);
    DrawText(a, 120, y + 30, FONT_L, COL_TEXT);
    DrawText(b, 290, y + 36, FONT_S, COL_DIM);
    if (have && s->load.valid) {
        snprintf(a, sizeof(a), "%.0f mW", s->load.power_mW);
        snprintf(b, sizeof(b), "%.2f V  %.0f mA", s->load.voltage_V, s->load.current_mA);
    } else {
        snprintf(a, sizeof(a), "n/a"); snprintf(b, sizeof(b), "measurement missing");
    }
    DrawText("Load", 28, y + 80, FONT_M, COL_LOAD);
    DrawText(a, 120, y + 76, FONT_L, COL_TEXT);
    DrawText(b, 290, y + 82, FONT_S, COL_DIM);

    y += 140;
    panel(12, y, left_w, 150, "ENERGY (this session)");
    label_value(28, y + 34, "Solar energy", TextFormat("%.3f mWh", v->energy->solar.energy_mWh), COL_SOLAR);
    label_value(28, y + 56, "Load energy", TextFormat("%.3f mWh", v->energy->load.energy_mWh), COL_LOAD);
    label_value(28, y + 78, "Balance", TextFormat("%+.3f mWh (between sensors)", energy_balance_mWh(v->energy)), COL_TEXT);
    label_value(28, y + 100, "Avg / max solar", TextFormat("%.0f / %.0f mW",
                energy_avg_power_mW(&v->energy->solar), v->energy->solar.max_mW), COL_TEXT);
    cmp = energy_compare(v->energy, v->baseline);
    if (cmp.available) {
        label_value(28, y + 122, "Tracked vs fixed",
                    TextFormat("%.0f vs %.0f mW  (%+.1f %%)", cmp.tracked_mean_mW,
                               cmp.baseline_mean_mW, cmp.gain_pct),
                    cmp.gain_pct >= 0 ? COL_OK : COL_BAD);
    } else {
        label_value(28, y + 122, "Tracked vs fixed",
                    (v->baseline && v->baseline->loaded) ? "waiting for data" : "no baseline (--baseline)", COL_DIM);
    }

    y += 162;
    panel(12, y, left_w, 128, "BATTERY + ENERGY MANAGEMENT (commands)");
    if (have && s->battery_valid) {
        DrawText(TextFormat("%.3f V", s->battery_V), 28, y + 32, FONT_L, COL_TEXT);
        DrawText(TextFormat("band %s (not SoC)", protocol_battery_level_text(s->battery_level)),
                 170, y + 38, FONT_S,
                 s->battery_level == HG_BATTERY_CRITICAL ? COL_BAD
                 : s->battery_level == HG_BATTERY_LOW ? COL_WARN : COL_DIM);
    } else {
        DrawText("battery n/a", 28, y + 36, FONT_M, COL_DIM);
    }
    lamp(28, y + 72, "Critical load", have ? s->critical_load : HG_SWITCH_UNKNOWN);
    lamp(190, y + 72, "Secondary load", have ? s->secondary_load : HG_SWITCH_UNKNOWN);
    DrawText(TextFormat("Source: %s", have ? protocol_source_text(s->source) : "n/a"),
             28, y + 98, FONT_S, have && s->source == HG_SOURCE_SOLAR ? COL_SOLAR : COL_TEXT);
    DrawText(TextFormat("switches %lu  sheds %lu", (unsigned long)v->energy->source_switches,
                        (unsigned long)v->energy->secondary_shed_events),
             240, y + 98, FONT_S, COL_DIM);

    y += 140;
    panel(12, y, left_w, 150, "TRACKING (commanded angle, light error)");
    DrawText("axis        cmd    err     MAE   RMSE  in band  settle", 28, y + 32, 14, COL_DIM);
    {
        const AxisMeasurement *ax[2] = {&s->horizontal, &s->vertical};
        const PIDAxisStatistics *ps[2] = {&v->pid->horizontal, &v->pid->vertical};
        const char *names[2] = {"Horizontal", "Vertical"};
        const Color cols[2] = {COL_H, COL_V};
        int k;
        for (k = 0; k < 2; ++k) {
            const int row = y + 54 + k * 24;
            DrawText(names[k], 28, row, FONT_S, cols[k]);
            DrawText(have && ax[k]->command_valid ? TextFormat("%3.0f", ax[k]->command_deg) : "n/a",
                     130, row, FONT_S, COL_TEXT);
            DrawText(have && ax[k]->pid.error_valid ? TextFormat("%+3.0f%%", ax[k]->pid.error_pct) : "n/a",
                     185, row, FONT_S, COL_TEXT);
            DrawText(TextFormat("%5.2f  %5.2f  %4.0f%%  %s", pid_mae(ps[k]), pid_rmse(ps[k]),
                                pid_deadzone_fraction(ps[k]) * 100.0,
                                ps[k]->settle_events ? TextFormat("%.1fs", pid_mean_settle_ms(ps[k]) / 1000.0) : "-"),
                     240, row, FONT_S, COL_TEXT);
        }
    }
    /* LDR quad: brighter square = more light */
    if (have && s->ldr_valid) {
        int k;
        for (k = 0; k < HG_LDR_COUNT; ++k) {
            const unsigned char g = (unsigned char)(s->ldr[k] * 255u / 1023u);
            const int qx = 28 + (k % 2) * 26;
            const int qy = y + 108 + (k / 2) * 18;
            DrawRectangle(qx, qy, 24, 16, (Color){g, g, (unsigned char)(g / 2u), 255});
        }
        DrawText(TextFormat("LDR %u %u %u %u", s->ldr[0], s->ldr[1], s->ldr[2], s->ldr[3]),
                 90, y + 118, FONT_S, COL_DIM);
    }

    /* ---- right side: graphs ---- */
    {
        const int gx = left_w + 110;
        const int gw = W - gx - 24;
        const int gh = (H - 56 - 120) / 2 - 40;
        Rectangle pa = {(float)gx, 100.0f, (float)gw, (float)gh};
        Rectangle ea = {(float)gx, 100.0f + gh + 80.0f, (float)gw, (float)gh};
        double peak = series_peak(v->history, get_solar);
        double p2 = series_peak(v->history, get_load);
        double ep;
        if (p2 > peak) peak = p2;
        if (peak < 100.0) peak = 100.0;
        peak *= 1.1;

        DrawText("Power  (solar / load)", gx, 72, FONT_M, COL_TEXT);
        DrawText("solar", gx + 260, 76, FONT_S, COL_SOLAR);
        DrawText("load", gx + 320, 76, FONT_S, COL_LOAD);
        graph_frame(pa, 0.0, peak, "mW");
        plot_series(v->history, get_solar, COL_SOLAR, pa, 0.0, peak);
        plot_series(v->history, get_load, COL_LOAD, pa, 0.0, peak);

        ep = series_peak(v->history, get_h);
        if (series_peak(v->history, get_v) > ep) ep = series_peak(v->history, get_v);
        if (ep < 10.0) ep = 10.0;
        DrawText("PID tracking error  (horizontal / vertical)", gx, (int)ea.y - 28, FONT_M, COL_TEXT);
        DrawText("H", gx + 470, (int)ea.y - 24, FONT_S, COL_H);
        DrawText("V", gx + 490, (int)ea.y - 24, FONT_S, COL_V);
        graph_frame(ea, -ep, ep, "%");
        {
            /* dead band drawn as a translucent strip around zero */
            const float band = (float)(v->pid->deadband_pct / (2.0 * ep)) * ea.height;
            DrawRectangle((int)ea.x, (int)(ea.y + ea.height / 2 - band), (int)ea.width,
                          (int)(2 * band), (Color){90, 220, 140, 30});
        }
        plot_series(v->history, get_h, COL_H, ea, -ep, ep);
        plot_series(v->history, get_v, COL_V, ea, -ep, ep);
    }

    /* ---- status bar ---- */
    DrawRectangle(0, H - 30, W, 30, COL_PANEL);
    DrawText(TextFormat("lines %lu  valid %lu  rejected %lu  restarts %lu   |   CSV: %s (%lu rows)   |   %s   |   keys: P ping  S status  H header  Q quit",
                        (unsigned long)st->comm.lines_total, (unsigned long)st->comm.lines_telemetry,
                        (unsigned long)st->comm.lines_rejected, (unsigned long)st->device_restarts,
                        v->logging ? v->csv_path : "off", (unsigned long)v->csv_rows,
                        st->last_error[0] ? st->last_error : "no errors"),
             12, H - 23, 14, COL_DIM);

    EndDrawing();
#ifdef HG_GUI_SELFTEST
    {   /* developer check only: saves one picture of the window */
        static int frames = 0;
        if (++frames == HG_GUI_SELFTEST) {
            TakeScreenshot("gui_selftest.png");
        }
    }
#endif
    return true;
}

#endif /* HG_WITH_RAYLIB */
