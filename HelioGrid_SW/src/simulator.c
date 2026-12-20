/**
 * @file    simulator.c
 * @brief   Simulated Arduino. See simulator.h for the scenario.
 *
 * The firmware constants mirrored here (gains, limits, thresholds, periods)
 * come from HelioGrid/Config.h and are all marked [PROVISIONAL] there.
 */
#include "simulator.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "protocol.h"

#define SIM_PI              3.14159265358979323846
#define SCENARIO_S          600.0     /* scenario length, simulated seconds */
#define RESTART_AT_S        330.0     /* one simulated Arduino reset        */
#define CORRUPT_ONE_IN      25u       /* about 1 line in 25 is damaged      */

/* Firmware values (HelioGrid/Config.h) */
#define FW_TRACKING_MS      50.0
#define FW_ENERGY_MS        500.0
#define FW_KP               0.05
#define FW_MAX_STEP_DEG     2.0
#define FW_DEADBAND         3
#define FW_MIN_TOTAL_LIGHT  200
#define FW_SERVO_MIN        10.0
#define FW_SERVO_MAX        170.0
#define FW_HOME_DEG         90.0
#define FW_BAT_FULL_MV      4050
#define FW_BAT_LOW_MV       3400
#define FW_BAT_CRIT_MV      3200
#define FW_BAT_HYST_MV      100
#define FW_SURPLUS_ON_MW    500.0
#define FW_SURPLUS_OFF_MW   100.0
#define FW_SOURCE_LOCK_MS   10000.0

/* Toy plant model (simulation only) */
#define PANEL_MAX_MW        1300.0
#define CRITICAL_LOAD_MW    250.0
#define SECONDARY_LOAD_MW   300.0
#define CHARGER_EFFICIENCY  0.85
#define BATTERY_CAP_MWH     12.0     /* tiny on purpose: fast transitions */

/* ------------------------------------------------------------------------ */
/* Random numbers: xorshift32, small and deterministic for a given seed      */
/* ------------------------------------------------------------------------ */
static uint32_t rng_next(Simulator *sim)
{
    uint32_t x = sim->rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    sim->rng_state = x;
    return x;
}

static double rng_unit(Simulator *sim)  /* 0.0 <= value < 1.0 */
{
    return (double)(rng_next(sim) >> 8) / 16777216.0;
}

static double clamp(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* ------------------------------------------------------------------------ */
/* Environment (sun, clouds) as a function of simulated time                 */
/* ------------------------------------------------------------------------ */
typedef struct {
    double azimuth_deg;
    double elevation_deg;
    double irradiance;     /* 0..1                                  */
    double shade_left;     /* 0..1 extra shading of the left side   */
    bool   solar_dropout;  /* solar INA219 not answering            */
} Environment;

static Environment environment_at(double t_s)
{
    Environment e;
    const double c = fmod(t_s, SCENARIO_S);
    const double w = 2.0 * SIM_PI / SCENARIO_S;

    e.azimuth_deg   = 90.0 + 50.0 * sin(w * c - 0.4);
    e.elevation_deg = 45.0 + 20.0 * sin(w * c + 0.5);
    e.irradiance    = 1.0;
    e.shade_left    = 0.0;
    e.solar_dropout = false;

    if (c >= 90.0 && c < 93.0) {          /* cloud edge arrives (left first) */
        e.shade_left = 0.8;
        e.irradiance = 0.7;
    } else if (c >= 93.0 && c < 105.0) {  /* sudden full shading            */
        e.irradiance = 0.15;
    } else if (c >= 105.0 && c < 108.0) { /* cloud edge leaves              */
        e.shade_left = 0.6;
        e.irradiance = 0.7;
    } else if (c >= 150.0 && c < 154.0) { /* sensor problem                 */
        e.solar_dropout = true;
    } else if (c >= 200.0 && c < 260.0) { /* dim, overcast                  */
        e.irradiance = 0.30;
    } else if (c >= 420.0 && c < 520.0) { /* evening                        */
        e.irradiance = 1.0 - 0.97 * (c - 420.0) / 100.0;
    } else if (c >= 520.0) {              /* dark                           */
        e.irradiance = 0.03;
    }
    return e;
}

/* ------------------------------------------------------------------------ */
/* Output text                                                               */
/* ------------------------------------------------------------------------ */
static void out_append(Simulator *sim, const char *text, size_t len)
{
    /* Move unread bytes to the front so the free space is in one piece. */
    if (sim->out_pos > 0u) {
        memmove(sim->out, sim->out + sim->out_pos, sim->out_len - sim->out_pos);
        sim->out_len -= sim->out_pos;
        sim->out_pos  = 0;
    }
    if (len > sizeof(sim->out) - sim->out_len) {
        return;  /* PC is not reading: drop, like a full USB buffer */
    }
    memcpy(sim->out + sim->out_len, text, len);
    sim->out_len += len;
}

static void out_line(Simulator *sim, const char *text)
{
    out_append(sim, text, strlen(text));
    out_append(sim, "\n", 1);
}

/* ------------------------------------------------------------------------ */
/* Firmware model                                                            */
/* ------------------------------------------------------------------------ */
static HgBatteryLevel band_of(long mv)
{
    if (mv < FW_BAT_CRIT_MV) return HG_BATTERY_CRITICAL;
    if (mv < FW_BAT_LOW_MV)  return HG_BATTERY_LOW;
    if (mv >= FW_BAT_FULL_MV) return HG_BATTERY_FULL;
    return HG_BATTERY_NORMAL;
}

/** Same idea as BatteryMonitor::classify(): down at once, up only after
 *  the voltage is a hysteresis margin above the threshold. */
static HgBatteryLevel classify_battery(long mv, HgBatteryLevel previous)
{
    const HgBatteryLevel now = band_of(mv);
    const HgBatteryLevel with_margin = band_of(mv - FW_BAT_HYST_MV);
    if (previous == HG_BATTERY_UNKNOWN || now < previous) {
        return now;
    }
    return with_margin > previous ? with_margin : previous;
}

static double battery_voltage(const Simulator *sim)
{
    return 3.0 + 1.2 * sim->battery_charge;  /* toy: 3.0 V empty, 4.2 V full */
}

/** Computes LDRs, solar and load for the current pointing and time. */
static void measure(Simulator *sim, TelemetrySample *s)
{
    const Environment env = environment_at(sim->sim_ms / 1000.0);
    const double dx = env.azimuth_deg - sim->pan_deg;
    const double dy = env.elevation_deg - sim->tilt_deg;
    const double ix = 0.6 * tanh(dx / 15.0);   /* left/right imbalance */
    const double iy = 0.6 * tanh(dy / 15.0);   /* top/bottom imbalance */
    const double off_deg = clamp(sqrt(dx * dx + dy * dy), 0.0, 90.0);
    const double facing = cos(off_deg * SIM_PI / 180.0);
    const double base = 20.0 + 230.0 * env.irradiance * (0.3 + 0.7 * facing);
    const double left_gain = 1.0 - env.shade_left;
    double raw[HG_LDR_COUNT];
    int i;

    raw[0] = base * (1.0 - ix) * (1.0 + iy) * left_gain; /* top-left     */
    raw[1] = base * (1.0 + ix) * (1.0 + iy);             /* top-right    */
    raw[2] = base * (1.0 - ix) * (1.0 - iy) * left_gain; /* bottom-left  */
    raw[3] = base * (1.0 + ix) * (1.0 - iy);             /* bottom-right */
    for (i = 0; i < HG_LDR_COUNT; ++i) {
        const double noisy = raw[i] + (rng_unit(sim) - 0.5) * 6.0;
        s->ldr[i] = (uint16_t)lround(clamp(noisy, 0.0, (double)HG_FW_LDR_MAX));
    }
    s->ldr_valid = true;

    /* Solar panel */
    if (env.solar_dropout) {
        s->solar.valid = false;
    } else {
        double p = PANEL_MAX_MW * env.irradiance * facing * (1.0 - 0.5 * env.shade_left);
        double v = env.irradiance > 0.01 ? 5.2 + 0.8 * clamp(env.irradiance * 3.0, 0.0, 1.0)
                                         : 0.3;
        p *= 1.0 + (rng_unit(sim) - 0.5) * 0.02;   /* 1 % noise */
        if (p < 0.0) p = 0.0;
        s->solar.valid      = true;
        s->solar.voltage_V  = (float)v;
        s->solar.power_mW   = (float)p;
        s->solar.current_mA = (float)(p / v);
    }

    /* Load side (the load INA219 also gives the battery voltage) */
    {
        const double vb = battery_voltage(sim);
        double p = 0.0;
        if (s->critical_load == HG_SWITCH_ON)  p += CRITICAL_LOAD_MW;
        if (s->secondary_load == HG_SWITCH_ON) p += SECONDARY_LOAD_MW;
        s->load.valid      = true;
        s->load.voltage_V  = (float)vb;
        s->load.power_mW   = (float)p;
        s->load.current_mA = (float)(p / vb);
        s->battery_valid   = true;
        s->battery_V       = (float)vb;
    }
}

/** One firmware tracking update (DualAxisTracker::update). */
static void tracking_step(Simulator *sim, bool *have_last)
{
    TelemetrySample *s = &sim->current;
    long total, left, right, top, bottom, pan, tilt;

    measure(sim, s);
    total  = (long)s->ldr[0] + s->ldr[1] + s->ldr[2] + s->ldr[3];
    if (total < FW_MIN_TOTAL_LIGHT) {
        s->horizontal.pid.error_valid = false;   /* too dark: hold */
        s->vertical.pid.error_valid   = false;
        s->horizontal.pid.output_valid = false;
        s->vertical.pid.output_valid   = false;
        *have_last = false;
        return;
    }
    left   = (long)s->ldr[0] + s->ldr[2];
    right  = (long)s->ldr[1] + s->ldr[3];
    top    = (long)s->ldr[0] + s->ldr[1];
    bottom = (long)s->ldr[2] + s->ldr[3];
    pan  = (right - left) * 100 / total;   /* integer division, like fw */
    tilt = (top - bottom) * 100 / total;
    if (pan > -FW_DEADBAND && pan < FW_DEADBAND)   pan = 0;
    if (tilt > -FW_DEADBAND && tilt < FW_DEADBAND) tilt = 0;

    s->horizontal.pid.error_valid = true;
    s->horizontal.pid.error_pct   = (float)pan;
    s->vertical.pid.error_valid   = true;
    s->vertical.pid.error_pct     = (float)tilt;

    if (*have_last) {
        /* P-only, because the firmware's Ki = Kd = 0 at the moment. */
        sim->pan_out_deg  = clamp(FW_KP * (double)pan,  -FW_MAX_STEP_DEG, FW_MAX_STEP_DEG);
        sim->tilt_out_deg = clamp(FW_KP * (double)tilt, -FW_MAX_STEP_DEG, FW_MAX_STEP_DEG);
        sim->pan_deg  = clamp(sim->pan_deg + sim->pan_out_deg, FW_SERVO_MIN, FW_SERVO_MAX);
        sim->tilt_deg = clamp(sim->tilt_deg + sim->tilt_out_deg, FW_SERVO_MIN, FW_SERVO_MAX);
        s->horizontal.pid.output_valid = true;
        s->horizontal.pid.output_deg   = (float)sim->pan_out_deg;
        s->vertical.pid.output_valid   = true;
        s->vertical.pid.output_deg     = (float)sim->tilt_out_deg;
    }
    *have_last = true;
    s->horizontal.command_valid = true;
    s->horizontal.command_deg   = (float)floor(sim->pan_deg + 0.5);
    s->vertical.command_valid   = true;
    s->vertical.command_deg     = (float)floor(sim->tilt_deg + 0.5);
}

/** Battery integration over dt_ms, then the firmware's energy decisions. */
static void energy_step(Simulator *sim, double dt_ms)
{
    TelemetrySample *s = &sim->current;
    const double solar = s->solar.valid ? s->solar.power_mW : 0.0;
    const double net_mW = CHARGER_EFFICIENCY * solar - s->load.power_mW;
    long mv;

    sim->battery_charge += net_mW * (dt_ms / 3600000.0) / BATTERY_CAP_MWH;
    sim->battery_charge = clamp(sim->battery_charge, 0.0, 1.0);

    mv = lround(battery_voltage(sim) * 1000.0);
    sim->battery_level = classify_battery(mv, sim->battery_level);
    s->battery_level = sim->battery_level;

    /* EnergyManager::update */
    switch (sim->battery_level) {
    case HG_BATTERY_CRITICAL:
        s->critical_load = HG_SWITCH_OFF; s->secondary_load = HG_SWITCH_OFF; break;
    case HG_BATTERY_LOW:
        s->critical_load = HG_SWITCH_ON;  s->secondary_load = HG_SWITCH_OFF; break;
    default:
        s->critical_load = HG_SWITCH_ON;  s->secondary_load = HG_SWITCH_ON;  break;
    }
    s->commands_valid = true;

    /* EnergyManager::decideSource */
    {
        HgPowerSource wanted = sim->source;
        if (!s->solar.valid || !s->load.valid) {
            wanted = HG_SOURCE_BATTERY;
            if (sim->source != wanted) {
                sim->source = wanted;
                sim->last_switch_uptime_ms = sim->uptime_ms;
                sim->has_switched = true;
            }
        } else {
            const double surplus = s->solar.power_mW - s->load.power_mW;
            if (sim->source == HG_SOURCE_BATTERY && surplus > FW_SURPLUS_ON_MW) {
                wanted = HG_SOURCE_SOLAR;
            } else if (sim->source == HG_SOURCE_SOLAR && surplus < FW_SURPLUS_OFF_MW) {
                wanted = HG_SOURCE_BATTERY;
            }
            if (wanted != sim->source &&
                (!sim->has_switched ||
                 sim->uptime_ms - sim->last_switch_uptime_ms >= FW_SOURCE_LOCK_MS)) {
                sim->source = wanted;
                sim->last_switch_uptime_ms = sim->uptime_ms;
                sim->has_switched = true;
            }
        }
        s->source = sim->source;
    }
}

/** Damages a finished line in one of several realistic ways.
 *  @return true when the line must be sent WITHOUT its newline. */
static bool corrupt_line(Simulator *sim, char *line, size_t *len)
{
    const uint32_t kind = rng_next(sim) % 6u;
    size_t pos;

    if (*len < 8u) {
        return false;
    }
    pos = 3u + (size_t)(rng_next(sim) % (uint32_t)(*len - 4u));
    switch (kind) {
    case 0: /* bytes lost: line cut short */
        *len = pos;
        line[*len] = '\0';
        break;
    case 1: /* one character changed by noise */
        line[pos] = 'x';
        break;
    case 2: /* a control byte appears (e.g. electrical noise) */
        line[pos] = (char)0x07;
        break;
    case 3: { /* a comma lost -> wrong field count */
        char *comma = strchr(line + 3, ',');
        if (comma != NULL) {
            memmove(comma, comma + 1, strlen(comma + 1) + 1u);
            (*len)--;
        }
        break;
    }
    case 4: { /* value out of range: first LDR = 5000 */
        char *first = strchr(line, ',');
        char *second = first ? strchr(first + 1, ',') : NULL;  /* after uptime */
        char *third = second ? strchr(second + 1, ',') : NULL;
        if (second != NULL && third != NULL &&
            *len + 4u < HG_LINE_MAX) {
            char rest[HG_LINE_MAX + 1];
            snprintf(rest, sizeof(rest), "%s", third);
            snprintf(second + 1, HG_LINE_MAX - (size_t)(second + 1 - line), "5000%s", rest);
            *len = strlen(line);
        }
        break;
    }
    default: /* newline lost: this line merges with the next one */
        return true;
    }
    return false;
}

static void send_telemetry(Simulator *sim, bool allow_corruption)
{
    char   line[HG_LINE_MAX + 1];
    size_t len;
    bool   drop_newline = false;

    sim->sequence++;
    sim->current.sequence         = sim->sequence;
    sim->current.device_uptime_ms = (uint32_t)sim->uptime_ms;
    sim->current.servos_enabled   = true;
    sim->current.hw_enabled       = true;   /* pretends to be real hardware */
    sim->current.fault_flags_valid = true;
    sim->current.fault_flags      = 0;

    len = protocol_format_sample(&sim->current,
                                 sim->extended ? HG_PROTOCOL_V2_PROVISIONAL
                                               : HG_PROTOCOL_V1,
                                 line, sizeof(line));
    if (len == 0u) {
        return;
    }
    if (allow_corruption && sim->lines_sent > 3u &&
        rng_next(sim) % CORRUPT_ONE_IN == 0u) {
        drop_newline = corrupt_line(sim, line, &len);
        sim->corrupted_sent++;
    }
    out_append(sim, line, len);
    if (!drop_newline) {
        out_append(sim, "\n", 1);
    }
    sim->lines_sent++;
}

/** Arduino reset: what setup() does in the firmware. */
static void boot(Simulator *sim)
{
    sim->uptime_ms         = 0.0;
    sim->next_tracking_ms  = FW_TRACKING_MS;
    sim->next_telemetry_ms = (double)HG_FW_TELEMETRY_INTERVAL_MS;
    sim->pan_deg  = FW_HOME_DEG;
    sim->tilt_deg = FW_HOME_DEG;
    sim->pan_out_deg = sim->tilt_out_deg = 0.0;
    sim->source = HG_SOURCE_BATTERY;
    sim->has_switched = false;
    sim->battery_level = HG_BATTERY_UNKNOWN;
    sim->current.critical_load  = HG_SWITCH_OFF;
    sim->current.secondary_load = HG_SWITCH_OFF;
    sim->current.source         = HG_SOURCE_BATTERY;
    sim->current.commands_valid = false;
    sim->current.horizontal.pid.error_valid = false;
    sim->current.vertical.pid.error_valid   = false;
    sim->current.horizontal.command_valid = true;
    sim->current.horizontal.command_deg   = (float)FW_HOME_DEG;
    sim->current.vertical.command_valid   = true;
    sim->current.vertical.command_deg     = (float)FW_HOME_DEG;
    out_line(sim, "# HelioGrid started (SIMULATOR)");
    out_line(sim, protocol_expected_header());
}

/* ------------------------------------------------------------------------ */
/* Public API                                                                */
/* ------------------------------------------------------------------------ */

void simulator_init(Simulator *sim, uint32_t seed, bool extended, double speed)
{
    memset(sim, 0, sizeof(*sim));
    sim->rng_state      = seed != 0u ? seed : 0x12345678u;  /* never 0 */
    sim->extended       = extended;
    sim->speed          = speed > 0.0 ? speed : 1.0;
    sim->battery_charge = 0.40;
}

double simulator_time_s(const Simulator *sim) { return sim->sim_ms / 1000.0; }

size_t simulator_poll(Simulator *sim, uint64_t now_ms, uint8_t *out,
                      size_t capacity)
{
    double remaining;
    size_t pending, chunk;

    if (!sim->started) {
        sim->started      = true;
        sim->last_real_ms = now_ms;
        boot(sim);
    }

    /* Real elapsed time -> simulated elapsed time. Capped so that a paused
     * program does not have to simulate hours in one call. */
    remaining = (now_ms > sim->last_real_ms)
                    ? (double)(now_ms - sim->last_real_ms) * sim->speed
                    : 0.0;
    if (remaining > 5000.0) {
        remaining = 5000.0;
    }
    sim->last_real_ms = now_ms;

    /* Event loop: jump from one firmware task deadline to the next. */
    for (;;) {
        static const double eps = 1e-9;
        const double next = sim->next_tracking_ms < sim->next_telemetry_ms
                                ? sim->next_tracking_ms
                                : sim->next_telemetry_ms;
        const double step = next - sim->uptime_ms;
        if (step > remaining + eps) {
            sim->uptime_ms += remaining;
            sim->sim_ms    += remaining;
            break;
        }
        sim->uptime_ms = next;
        sim->sim_ms   += step;
        remaining     -= step;

        if (sim->next_tracking_ms <= sim->uptime_ms + eps) {
            /* have_last lives in the error-valid flag pair: the firmware
             * skips the PID on the first update after darkness. */
            bool have_last = sim->current.horizontal.pid.error_valid;
            tracking_step(sim, &have_last);
            sim->next_tracking_ms += FW_TRACKING_MS;
            if (fmod(sim->uptime_ms, FW_ENERGY_MS) < FW_TRACKING_MS / 2.0) {
                energy_step(sim, FW_ENERGY_MS);
            }
        }
        if (sim->next_telemetry_ms <= sim->uptime_ms + eps) {
            send_telemetry(sim, true);
            sim->next_telemetry_ms += (double)HG_FW_TELEMETRY_INTERVAL_MS;
        }
        if (!sim->restart_done && sim->sim_ms >= RESTART_AT_S * 1000.0) {
            sim->restart_done = true;
            sim->restarts++;
            boot(sim);
        }
    }

    /* Hand out a random-length fragment of what is waiting. */
    pending = sim->out_len - sim->out_pos;
    if (pending == 0u || out == NULL || capacity == 0u) {
        return 0;
    }
    {
        const size_t spread = pending / 2u > 48u ? pending / 2u : 48u;
        chunk = 1u + (size_t)(rng_next(sim) % (uint32_t)spread);
    }
    if (chunk > pending)  chunk = pending;
    if (chunk > capacity) chunk = capacity;
    memcpy(out, sim->out + sim->out_pos, chunk);
    sim->out_pos += chunk;
    if (sim->out_pos == sim->out_len) {
        sim->out_pos = 0;
        sim->out_len = 0;
    }
    sim->chunks++;
    return chunk;
}

void simulator_write(Simulator *sim, const uint8_t *data, size_t length)
{
    size_t i;

    for (i = 0; i < length; ++i) {
        const char c = (char)data[i];
        if (c == '\r') {
            continue;
        }
        if (c != '\n') {
            if (sim->cmd_len < sizeof(sim->cmd) - 1u) {
                sim->cmd[sim->cmd_len++] = c;
            } else {
                sim->cmd_len = sizeof(sim->cmd);  /* mark overflow */
            }
            continue;
        }
        if (sim->cmd_len >= sizeof(sim->cmd)) {
            out_line(sim, "ERR line too long");
        } else if (sim->cmd_len > 0u) {
            sim->cmd[sim->cmd_len] = '\0';
            if (strcmp(sim->cmd, "PING") == 0) {
                out_line(sim, "PONG");
            } else if (strcmp(sim->cmd, "STATUS") == 0) {
                if (sim->started) {
                    send_telemetry(sim, false);
                }
            } else if (strcmp(sim->cmd, "HEADER") == 0) {
                out_line(sim, protocol_expected_header());
            } else if (strcmp(sim->cmd, "HELP") == 0) {
                out_line(sim, "# commands: PING STATUS HEADER HELP");
            } else {
                out_line(sim, "ERR unknown command");
            }
        }
        sim->cmd_len = 0;
    }
}
