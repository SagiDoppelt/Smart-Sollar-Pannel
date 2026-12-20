/**
 * @file    protocol.c
 * @brief   Line classification, commands and line formatting.
 */
#include "protocol.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* Must stay identical to Telemetry::sendHeader() in the firmware. */
static const char k_expected_header[] =
    "#HG,uptime_ms,ldr0,ldr1,ldr2,ldr3,pan_err_pct,tilt_err_pct,"
    "pan_cmd_deg,tilt_cmd_deg,servos_on,solar_mV,solar_mA,"
    "solar_mW,load_mV,load_mA,load_mW,bat_mV,bat_level,"
    "crit_load,sec_load,source,cmd_valid,hw_enabled";

/** @return true when line begins with prefix. */
static bool starts_with(const char *line, const char *prefix)
{
    return strncmp(line, prefix, strlen(prefix)) == 0;
}

HgLineType protocol_classify_line(const char *line)
{
    if (line == NULL || line[0] == '\0') {
        return HG_LINE_EMPTY;
    }
    /* Order matters: "HGX," must be tested before "HG,". */
    if (starts_with(line, HG_V2_PREFIX ",")) return HG_LINE_TELEMETRY_V2;
    if (starts_with(line, HG_V1_PREFIX ",")) return HG_LINE_TELEMETRY_V1;
    if (starts_with(line, HG_HEADER_PREFIX)) return HG_LINE_HEADER;
    if (line[0] == '#')                      return HG_LINE_COMMENT;
    if (strcmp(line, "PONG") == 0)           return HG_LINE_PONG;
    if (starts_with(line, "ERR"))            return HG_LINE_DEVICE_ERROR;
    return HG_LINE_UNKNOWN;
}

const char *protocol_line_type_name(HgLineType type)
{
    switch (type) {
    case HG_LINE_EMPTY:        return "empty";
    case HG_LINE_TELEMETRY_V1: return "telemetry-v1";
    case HG_LINE_TELEMETRY_V2: return "telemetry-v2";
    case HG_LINE_HEADER:       return "header";
    case HG_LINE_COMMENT:      return "comment";
    case HG_LINE_PONG:         return "pong";
    case HG_LINE_DEVICE_ERROR: return "device-error";
    case HG_LINE_UNKNOWN:      return "unknown";
    }
    return "unknown";
}

const char *protocol_expected_header(void) { return k_expected_header; }

bool protocol_header_matches(const char *line)
{
    return line != NULL && strcmp(line, k_expected_header) == 0;
}

size_t protocol_format_command(HgCommand command, char *out, size_t capacity)
{
    const char *text = NULL;
    size_t      len;

    switch (command) {
    case HG_CMD_PING:   text = "PING\n";   break;
    case HG_CMD_STATUS: text = "STATUS\n"; break;
    case HG_CMD_HEADER: text = "HEADER\n"; break;
    case HG_CMD_HELP:   text = "HELP\n";   break;
    }
    if (text == NULL || out == NULL) {
        return 0;
    }
    len = strlen(text);
    if (len + 1u > capacity) {   /* +1 for '\0' */
        return 0;
    }
    memcpy(out, text, len + 1u);
    return len;
}

/* ------------------------------------------------------------------------ */
/* Word-valued fields                                                        */
/* ------------------------------------------------------------------------ */

bool protocol_parse_battery_level(const char *t, HgBatteryLevel *out)
{
    if (strcmp(t, "CRIT") == 0)       *out = HG_BATTERY_CRITICAL;
    else if (strcmp(t, "LOW") == 0)   *out = HG_BATTERY_LOW;
    else if (strcmp(t, "NORM") == 0)  *out = HG_BATTERY_NORMAL;
    else if (strcmp(t, "FULL") == 0)  *out = HG_BATTERY_FULL;
    else if (strcmp(t, HG_NA_TEXT) == 0) *out = HG_BATTERY_UNKNOWN;
    else return false;
    return true;
}

bool protocol_parse_switch(const char *t, HgSwitchState *out)
{
    if (strcmp(t, "ON") == 0)       *out = HG_SWITCH_ON;
    else if (strcmp(t, "OFF") == 0) *out = HG_SWITCH_OFF;
    else if (strcmp(t, HG_NA_TEXT) == 0) *out = HG_SWITCH_UNKNOWN;
    else return false;
    return true;
}

bool protocol_parse_source(const char *t, HgPowerSource *out)
{
    if (strcmp(t, "SOLAR") == 0)     *out = HG_SOURCE_SOLAR;
    else if (strcmp(t, "BATT") == 0) *out = HG_SOURCE_BATTERY;
    else if (strcmp(t, HG_NA_TEXT) == 0) *out = HG_SOURCE_UNKNOWN;
    else return false;
    return true;
}

const char *protocol_battery_level_text(HgBatteryLevel level)
{
    switch (level) {
    case HG_BATTERY_CRITICAL: return "CRIT";
    case HG_BATTERY_LOW:      return "LOW";
    case HG_BATTERY_NORMAL:   return "NORM";
    case HG_BATTERY_FULL:     return "FULL";
    case HG_BATTERY_UNKNOWN:  break;
    }
    return HG_NA_TEXT;
}

const char *protocol_switch_text(HgSwitchState state)
{
    switch (state) {
    case HG_SWITCH_ON:      return "ON";
    case HG_SWITCH_OFF:     return "OFF";
    case HG_SWITCH_UNKNOWN: break;
    }
    return HG_NA_TEXT;
}

const char *protocol_source_text(HgPowerSource source)
{
    switch (source) {
    case HG_SOURCE_SOLAR:   return "SOLAR";
    case HG_SOURCE_BATTERY: return "BATT";
    case HG_SOURCE_UNKNOWN: break;
    }
    return HG_NA_TEXT;
}

/* ------------------------------------------------------------------------ */
/* Formatting (message assembly for transmission)                            */
/* ------------------------------------------------------------------------ */

/** A small "string builder": appends formatted text without overflowing.
 *  Once anything fails to fit, ok becomes false and stays false. */
typedef struct {
    char  *out;
    size_t capacity;
    size_t length;
    bool   ok;
} LineWriter;

static void writer_append(LineWriter *w, const char *format, ...)
{
    va_list args;
    int     n;

    if (!w->ok) {
        return;
    }
    va_start(args, format);
    /* vsnprintf never writes more than (capacity - length) bytes and tells
     * us how many it WANTED to write; more than the room means truncated. */
    n = vsnprintf(w->out + w->length, w->capacity - w->length, format, args);
    va_end(args);
    if (n < 0 || (size_t)n >= w->capacity - w->length) {
        w->ok = false;
        return;
    }
    w->length += (size_t)n;
}

/** Appends ",<integer>" or ",NA". */
static void writer_field(LineWriter *w, bool valid, long value)
{
    if (valid) {
        writer_append(w, ",%ld", value);
    } else {
        writer_append(w, "," HG_NA_TEXT);
    }
}

static void writer_word(LineWriter *w, const char *word)
{
    writer_append(w, ",%s", word);
}

size_t protocol_format_sample(const TelemetrySample *s, uint8_t version,
                              char *out, size_t capacity)
{
    LineWriter w;
    int        i;

    if (out == NULL || capacity == 0u) {
        return 0;
    }
    w.out = out;
    w.capacity = capacity;
    w.length = 0;
    w.ok = true;
    out[0] = '\0';

    if (version == HG_PROTOCOL_V1) {
        writer_append(&w, "HG,%lu", (unsigned long)s->device_uptime_ms);
    } else if (version == HG_PROTOCOL_V2_PROVISIONAL) {
        writer_append(&w, "HGX,%u,%lu,%lu", (unsigned)HG_PROTOCOL_V2_PROVISIONAL,
                      (unsigned long)s->sequence,
                      (unsigned long)s->device_uptime_ms);
    } else {
        return 0;
    }

    for (i = 0; i < HG_LDR_COUNT; ++i) {
        writer_field(&w, s->ldr_valid, (long)s->ldr[i]);
    }
    /* The firmware sends whole numbers; lround rounds to nearest. */
    writer_field(&w, s->horizontal.pid.error_valid, lround(s->horizontal.pid.error_pct));
    writer_field(&w, s->vertical.pid.error_valid,   lround(s->vertical.pid.error_pct));
    writer_field(&w, s->horizontal.command_valid,   lround(s->horizontal.command_deg));
    writer_field(&w, s->vertical.command_valid,     lround(s->vertical.command_deg));
    writer_field(&w, true, s->servos_enabled ? 1 : 0);

    writer_field(&w, s->solar.valid, lround(s->solar.voltage_V * 1000.0f));
    writer_field(&w, s->solar.valid, lround(s->solar.current_mA));
    writer_field(&w, s->solar.valid, lround(s->solar.power_mW));
    writer_field(&w, s->load.valid,  lround(s->load.voltage_V * 1000.0f));
    writer_field(&w, s->load.valid,  lround(s->load.current_mA));
    writer_field(&w, s->load.valid,  lround(s->load.power_mW));

    writer_field(&w, s->battery_valid, lround(s->battery_V * 1000.0f));
    writer_word(&w, protocol_battery_level_text(s->battery_level));
    writer_word(&w, protocol_switch_text(s->critical_load));
    writer_word(&w, protocol_switch_text(s->secondary_load));
    writer_word(&w, protocol_source_text(s->source));
    writer_field(&w, true, s->commands_valid ? 1 : 0);
    writer_field(&w, true, s->hw_enabled ? 1 : 0);

    if (version == HG_PROTOCOL_V2_PROVISIONAL) {
        if (s->horizontal.pid.output_valid) {
            writer_append(&w, ",%.3f", (double)s->horizontal.pid.output_deg);
        } else {
            writer_append(&w, "," HG_NA_TEXT);
        }
        if (s->vertical.pid.output_valid) {
            writer_append(&w, ",%.3f", (double)s->vertical.pid.output_deg);
        } else {
            writer_append(&w, "," HG_NA_TEXT);
        }
        writer_field(&w, s->fault_flags_valid, (long)s->fault_flags);
    }

    if (!w.ok) {
        out[0] = '\0';
        return 0;
    }
    return w.length;
}
