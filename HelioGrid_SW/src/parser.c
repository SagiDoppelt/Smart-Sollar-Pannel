/**
 * @file    parser.c
 * @brief   Telemetry line parser. See parser.h for the checks performed.
 *
 * Technique: the line is copied into a local work buffer, and every ',' in
 * the copy is replaced by '\0'. Each field is then a small C string, and
 * fields[i] points to the first character of field i inside the copy:
 *
 *   work:   H G \0 1 2 3 4 \0 5 1 2 \0 ...
 *           ^       ^          ^
 *        fields[0] fields[1]  fields[2]
 *
 * The pointers point into "work", which is a local array, so they are only
 * valid inside parser_parse_telemetry(). Nothing is allocated on the heap.
 * (strtok is not used because it silently skips empty fields like ",,".)
 */
#include "parser.h"

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "protocol.h"

const char *parser_result_text(HgParseResult result)
{
    switch (result) {
    case HG_PARSE_OK:                return "ok";
    case HG_PARSE_ERR_NULL:          return "null input";
    case HG_PARSE_ERR_TOO_LONG:      return "line too long";
    case HG_PARSE_ERR_BAD_CHARACTER: return "non-printable character";
    case HG_PARSE_ERR_PREFIX:        return "unknown prefix";
    case HG_PARSE_ERR_VERSION:       return "unsupported version";
    case HG_PARSE_ERR_FIELD_COUNT:   return "wrong field count";
    case HG_PARSE_ERR_EMPTY_FIELD:   return "empty field";
    case HG_PARSE_ERR_NUMBER:        return "invalid number";
    case HG_PARSE_ERR_RANGE:         return "value out of range";
    case HG_PARSE_ERR_WORD:          return "unknown word";
    case HG_PARSE_ERR_INCONSISTENT:  return "inconsistent group";
    case HG_PARSE_RESULT_END:        break;
    }
    return "unknown";
}

/* ------------------------------------------------------------------------ */
/* Field helpers                                                             */
/* ------------------------------------------------------------------------ */

static bool is_na(const char *text) { return strcmp(text, HG_NA_TEXT) == 0; }

/** Strict integer conversion: the WHOLE field must be digits with an
 *  optional leading '-'. strtoll alone would accept " 12", "+12", "12abc".
 *  long long is used because "long" is only 32 bits on Windows, too small
 *  for an uptime near 4294967295. */
static HgParseResult parse_integer(const char *text, long long min,
                                   long long max, long long *out)
{
    char     *end = NULL;
    long long value;
    const char *digits = (text[0] == '-') ? text + 1 : text;

    if (digits[0] < '0' || digits[0] > '9') {
        return HG_PARSE_ERR_NUMBER;
    }
    errno = 0;
    value = strtoll(text, &end, 10);
    /* end points at the first character strtoll did NOT use; for a fully
     * numeric field that is the terminating '\0'. */
    if (errno == ERANGE || end == text || *end != '\0') {
        return HG_PARSE_ERR_NUMBER;
    }
    if (value < min || value > max) {
        return HG_PARSE_ERR_RANGE;
    }
    *out = value;
    return HG_PARSE_OK;
}

/** Strict decimal conversion (for the provisional PID output fields). */
static HgParseResult parse_decimal(const char *text, double min, double max,
                                   double *out)
{
    char  *end = NULL;
    double value;
    const char *digits = (text[0] == '-') ? text + 1 : text;

    if ((digits[0] < '0' || digits[0] > '9')) {
        return HG_PARSE_ERR_NUMBER;
    }
    errno = 0;
    value = strtod(text, &end);
    if (errno == ERANGE || end == text || *end != '\0' || !isfinite(value)) {
        return HG_PARSE_ERR_NUMBER;
    }
    if (value < min || value > max) {
        return HG_PARSE_ERR_RANGE;
    }
    *out = value;
    return HG_PARSE_OK;
}

/** Integer that may be "NA". *present tells which one it was. */
static HgParseResult parse_optional_integer(const char *text, long long min,
                                            long long max, long long *out,
                                            bool *present)
{
    if (is_na(text)) {
        *present = false;
        *out = 0;
        return HG_PARSE_OK;
    }
    *present = true;
    return parse_integer(text, min, max, out);
}

/** A 0/1 flag field. "NA" is not allowed (the firmware always sends it). */
static HgParseResult parse_flag(const char *text, bool *out)
{
    long long v = 0;
    HgParseResult r = parse_integer(text, 0, 1, &v);
    if (r == HG_PARSE_OK) {
        *out = (v == 1);
    }
    return r;
}

/* Convenience macro: run a check and leave the function on failure.
 * (A macro keeps the long field list below readable.) */
#define TRY(expr)                              \
    do {                                       \
        HgParseResult r_ = (expr);             \
        if (r_ != HG_PARSE_OK) { return r_; }  \
    } while (0)

/** Reads one INA219 channel (mV, mA, mW): all present or all "NA". */
static HgParseResult parse_power(char **f, PowerMeasurement *pm)
{
    long long mv = 0, ma = 0, mw = 0;
    bool has_v = false, has_i = false, has_p = false;

    TRY(parse_optional_integer(f[0], 0, 40000, &mv, &has_v));
    TRY(parse_optional_integer(f[1], -32768, 32767, &ma, &has_i));
    TRY(parse_optional_integer(f[2], 0, 200000, &mw, &has_p));

    if (has_v != has_i || has_v != has_p) {
        return HG_PARSE_ERR_INCONSISTENT;
    }
    pm->valid      = has_v;
    pm->voltage_V  = has_v ? (float)mv / 1000.0f : 0.0f;  /* mV -> V */
    pm->current_mA = has_v ? (float)ma : 0.0f;
    pm->power_mW   = has_v ? (float)mw : 0.0f;
    return HG_PARSE_OK;
}

/** Fills the 23 shared data fields. f points at the first data field. */
static HgParseResult parse_data_fields(char **f, TelemetrySample *s)
{
    long long v = 0;
    bool      present = false;
    int       i;
    int       ldr_present = 0;

    TRY(parse_integer(f[HG_F_UPTIME_MS], 0, 4294967295LL, &v));
    s->device_uptime_ms = (uint32_t)v;

    /* Four LDRs: all numbers or all NA. */
    for (i = 0; i < HG_LDR_COUNT; ++i) {
        TRY(parse_optional_integer(f[HG_F_LDR0 + i], 0, HG_FW_LDR_MAX, &v, &present));
        s->ldr[i] = (uint16_t)v;
        ldr_present += present ? 1 : 0;
    }
    if (ldr_present != 0 && ldr_present != HG_LDR_COUNT) {
        return HG_PARSE_ERR_INCONSISTENT;
    }
    s->ldr_valid = (ldr_present == HG_LDR_COUNT);

    /* PID errors share one validity flag in the firmware. */
    {
        long long pan = 0, tilt = 0;
        bool has_pan = false, has_tilt = false;
        TRY(parse_optional_integer(f[HG_F_PAN_ERR_PCT], -100, 100, &pan, &has_pan));
        TRY(parse_optional_integer(f[HG_F_TILT_ERR_PCT], -100, 100, &tilt, &has_tilt));
        if (has_pan != has_tilt) {
            return HG_PARSE_ERR_INCONSISTENT;
        }
        s->horizontal.pid.error_valid = has_pan;
        s->horizontal.pid.error_pct   = (float)pan;
        s->vertical.pid.error_valid   = has_tilt;
        s->vertical.pid.error_pct     = (float)tilt;
    }

    /* Commanded angles: each axis has its own flag. */
    TRY(parse_optional_integer(f[HG_F_PAN_CMD_DEG], 0, 180, &v, &present));
    s->horizontal.command_valid = present;
    s->horizontal.command_deg   = (float)v;
    TRY(parse_optional_integer(f[HG_F_TILT_CMD_DEG], 0, 180, &v, &present));
    s->vertical.command_valid = present;
    s->vertical.command_deg   = (float)v;

    TRY(parse_flag(f[HG_F_SERVOS_ON], &s->servos_enabled));

    TRY(parse_power(&f[HG_F_SOLAR_MV], &s->solar));
    TRY(parse_power(&f[HG_F_LOAD_MV], &s->load));

    TRY(parse_optional_integer(f[HG_F_BAT_MV], 0, 40000, &v, &present));
    s->battery_valid = present;
    s->battery_V     = present ? (float)v / 1000.0f : 0.0f;

    if (!protocol_parse_battery_level(f[HG_F_BAT_LEVEL], &s->battery_level) ||
        !protocol_parse_switch(f[HG_F_CRIT_LOAD], &s->critical_load) ||
        !protocol_parse_switch(f[HG_F_SEC_LOAD], &s->secondary_load) ||
        !protocol_parse_source(f[HG_F_SOURCE], &s->source)) {
        return HG_PARSE_ERR_WORD;
    }

    TRY(parse_flag(f[HG_F_CMD_VALID], &s->commands_valid));
    TRY(parse_flag(f[HG_F_HW_ENABLED], &s->hw_enabled));
    return HG_PARSE_OK;
}

/** Parses the 3 extra fields of the provisional v2 format. */
static HgParseResult parse_extra_fields(char **f, TelemetrySample *s)
{
    double d = 0.0;
    long long v = 0;
    bool present = false;

    if (is_na(f[HG_X_PAN_PID_OUT])) {
        s->horizontal.pid.output_valid = false;
    } else {
        TRY(parse_decimal(f[HG_X_PAN_PID_OUT], -180.0, 180.0, &d));
        s->horizontal.pid.output_valid = true;
        s->horizontal.pid.output_deg   = (float)d;
    }
    if (is_na(f[HG_X_TILT_PID_OUT])) {
        s->vertical.pid.output_valid = false;
    } else {
        TRY(parse_decimal(f[HG_X_TILT_PID_OUT], -180.0, 180.0, &d));
        s->vertical.pid.output_valid = true;
        s->vertical.pid.output_deg   = (float)d;
    }
    TRY(parse_optional_integer(f[HG_X_FAULT_FLAGS], 0, 65535, &v, &present));
    s->fault_flags_valid = present;
    s->fault_flags       = (uint16_t)v;
    return HG_PARSE_OK;
}

/* ------------------------------------------------------------------------ */
/* Public entry point                                                        */
/* ------------------------------------------------------------------------ */

HgParseResult parser_parse_telemetry(const char *line, TelemetrySample *out)
{
    char            work[HG_LINE_MAX + 1];
    char           *fields[HG_MAX_FIELDS];
    size_t          field_count = 0;
    size_t          length = 0;
    size_t          i;
    TelemetrySample sample;   /* filled first; copied to *out only at the end */

    if (line == NULL || out == NULL) {
        return HG_PARSE_ERR_NULL;
    }

    /* 1+2. Length and characters, without reading past HG_LINE_MAX + 1. */
    while (line[length] != '\0') {
        const unsigned char c = (unsigned char)line[length];
        if (length >= HG_LINE_MAX) {
            return HG_PARSE_ERR_TOO_LONG;
        }
        if (c < 0x20u || c > 0x7Eu) {
            return HG_PARSE_ERR_BAD_CHARACTER;
        }
        length++;
    }
    memcpy(work, line, length + 1u);  /* fits: length <= HG_LINE_MAX */

    /* 4a. Split on ','. Count fields even beyond the array so that a line
     *     with too many fields is reported, but never store past the end. */
    fields[field_count++] = &work[0];
    for (i = 0; i < length; ++i) {
        if (work[i] == ',') {
            work[i] = '\0';
            if (field_count < HG_MAX_FIELDS) {
                fields[field_count] = &work[i + 1u];
            }
            field_count++;
        }
    }

    memset(&sample, 0, sizeof(sample));

    /* 3. Prefix and version. */
    if (strcmp(fields[0], HG_V1_PREFIX) == 0) {
        sample.protocol_version = HG_PROTOCOL_V1;
        if (field_count != HG_V1_TOKEN_COUNT) {
            return HG_PARSE_ERR_FIELD_COUNT;
        }
    } else if (strcmp(fields[0], HG_V2_PREFIX) == 0) {
        long long version = 0;
        if (field_count < 2u) {
            return HG_PARSE_ERR_FIELD_COUNT;
        }
        if (parse_integer(fields[1], 0, 255, &version) != HG_PARSE_OK ||
            version != HG_PROTOCOL_V2_PROVISIONAL) {
            return HG_PARSE_ERR_VERSION;
        }
        sample.protocol_version = HG_PROTOCOL_V2_PROVISIONAL;
        if (field_count != HG_V2_TOKEN_COUNT) {
            return HG_PARSE_ERR_FIELD_COUNT;
        }
    } else {
        return HG_PARSE_ERR_PREFIX;
    }

    /* 4b. No empty fields. */
    for (i = 0; i < field_count; ++i) {
        if (fields[i][0] == '\0') {
            return HG_PARSE_ERR_EMPTY_FIELD;
        }
    }

    /* 5-7. Values. */
    if (sample.protocol_version == HG_PROTOCOL_V1) {
        TRY(parse_data_fields(&fields[HG_V1_DATA_OFFSET], &sample));
        sample.sequence_from_fw = false;  /* data manager assigns one */
    } else {
        long long seq = 0;
        TRY(parse_integer(fields[2], 0, 4294967295LL, &seq));
        sample.sequence         = (uint32_t)seq;
        sample.sequence_from_fw = true;
        TRY(parse_data_fields(&fields[HG_V2_DATA_OFFSET], &sample));
        TRY(parse_extra_fields(&fields[HG_V2_DATA_OFFSET + HG_DATA_FIELD_COUNT],
                               &sample));
        sample.status_flags |= HG_STATUS_EXTENDED;
    }
    if (!sample.hw_enabled) {
        sample.status_flags |= HG_STATUS_FW_MOCK;
    }

    *out = sample;  /* the only write to the caller's memory */
    return HG_PARSE_OK;
}
