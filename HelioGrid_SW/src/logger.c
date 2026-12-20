/**
 * @file    logger.c
 * @brief   CSV sample log and summary file.
 */
#include "logger.h"

#include <string.h>
#include <time.h>

#include "protocol.h"

static const char k_sample_header[] =
    "pc_time,pc_time_ms,data_source,protocol_version,sequence,"
    "device_uptime_ms," HG_COL_TIMELINE "," HG_COL_SEGMENT ",dt_ms,status_flags,"
    "ldr0_adc,ldr1_adc,ldr2_adc,ldr3_adc,"
    "h_cmd_deg,v_cmd_deg,h_error_pct,v_error_pct,h_pid_out_deg,v_pid_out_deg,"
    "servos_enabled,"
    "solar_voltage_V,solar_current_mA," HG_COL_SOLAR_POWER ","
    "load_voltage_V,load_current_mA,load_power_mW,"
    "battery_voltage_V,battery_level,"
    "critical_load_cmd,secondary_load_cmd,source_cmd,commands_valid,"
    "fw_hw_enabled,fault_flags";

const char *logger_sample_header(void) { return k_sample_header; }

void logger_init(CsvLogger *log)
{
    memset(log, 0, sizeof(*log));
}

static void set_error(char *error, size_t size, const char *text,
                      const char *path)
{
    if (error != NULL && size > 0u) {
        snprintf(error, size, "%s: %s", text, path);
    }
}

/** Reads the first line of an existing file into out (newline removed).
 *  @return false if the file does not exist. */
static bool read_first_line(const char *path, char *out, size_t size)
{
    FILE  *f = fopen(path, "r");
    size_t len;

    if (f == NULL) {
        return false;
    }
    out[0] = '\0';
    if (fgets(out, (int)size, f) == NULL) {
        out[0] = '\0';  /* empty file */
    }
    fclose(f);
    len = strlen(out);
    while (len > 0u && (out[len - 1u] == '\n' || out[len - 1u] == '\r')) {
        out[--len] = '\0';
    }
    return true;
}

bool logger_open(CsvLogger *log, const char *path, bool simulated,
                 char *error, size_t error_size)
{
    char first[1024];
    bool append = false;

    logger_close(log);
    if (path == NULL || path[0] == '\0' || strlen(path) >= sizeof(log->path)) {
        set_error(error, error_size, "invalid CSV path", path ? path : "(null)");
        return false;
    }

    if (read_first_line(path, first, sizeof(first)) && first[0] != '\0') {
        if (strcmp(first, k_sample_header) != 0) {
            set_error(error, error_size,
                      "file exists with a different format, not touching it",
                      path);
            return false;
        }
        append = true;
    }

    log->file = fopen(path, append ? "a" : "w");
    if (log->file == NULL) {
        set_error(error, error_size, "cannot create CSV file (does the folder exist?)",
                  path);
        return false;
    }
    if (!append && fprintf(log->file, "%s\n", k_sample_header) < 0) {
        fclose(log->file);
        log->file = NULL;
        set_error(error, error_size, "cannot write CSV header", path);
        return false;
    }
    fflush(log->file);

    snprintf(log->path, sizeof(log->path), "%s", path);
    log->is_open   = true;
    log->simulated = simulated;
    return true;
}

/** Formats host wall time as "2026-12-20 14:03:07.250" (local time). */
static void format_wall_time(char *out, size_t size, uint64_t ms)
{
    time_t     seconds = (time_t)(ms / 1000u);
    struct tm *local = localtime(&seconds);
    if (local == NULL) {
        snprintf(out, size, "?");
        return;
    }
    {
        char base[32];
        strftime(base, sizeof(base), "%Y-%m-%d %H:%M:%S", local);
        snprintf(out, size, "%s.%03u", base, (unsigned)(ms % 1000u));
    }
}

/* Helpers that print a value, or an empty cell when invalid. */
static void cell_float(FILE *f, bool valid, double value, int decimals)
{
    if (valid) {
        fprintf(f, ",%.*f", decimals, value);
    } else {
        fputs(",", f);
    }
}

static void cell_uint(FILE *f, bool valid, unsigned long value)
{
    if (valid) {
        fprintf(f, ",%lu", value);
    } else {
        fputs(",", f);
    }
}

bool logger_write_sample(CsvLogger *log, const TelemetrySample *s)
{
    char  when[48];
    FILE *f;
    int   i;

    if (!log->is_open || log->file == NULL) {
        return false;
    }
    f = log->file;
    format_wall_time(when, sizeof(when), s->host_time_ms);

    fprintf(f, "%s,%llu,%s,%u,%lu,%lu,%llu,%lu",
            when, (unsigned long long)s->host_time_ms,
            (s->status_flags & HG_STATUS_SIMULATED) ? "SIMULATED" : "DEVICE",
            (unsigned)s->protocol_version, (unsigned long)s->sequence,
            (unsigned long)s->device_uptime_ms,
            (unsigned long long)s->timeline_ms, (unsigned long)s->segment);
    cell_uint(f, s->dt_valid, (unsigned long)s->dt_ms);
    fprintf(f, ",%u", (unsigned)s->status_flags);

    for (i = 0; i < HG_LDR_COUNT; ++i) {
        cell_uint(f, s->ldr_valid, (unsigned long)s->ldr[i]);
    }
    cell_float(f, s->horizontal.command_valid, s->horizontal.command_deg, 0);
    cell_float(f, s->vertical.command_valid, s->vertical.command_deg, 0);
    cell_float(f, s->horizontal.pid.error_valid, s->horizontal.pid.error_pct, 0);
    cell_float(f, s->vertical.pid.error_valid, s->vertical.pid.error_pct, 0);
    cell_float(f, s->horizontal.pid.output_valid, s->horizontal.pid.output_deg, 3);
    cell_float(f, s->vertical.pid.output_valid, s->vertical.pid.output_deg, 3);
    fprintf(f, ",%d", s->servos_enabled ? 1 : 0);

    cell_float(f, s->solar.valid, s->solar.voltage_V, 3);
    cell_float(f, s->solar.valid, s->solar.current_mA, 1);
    cell_float(f, s->solar.valid, s->solar.power_mW, 1);
    cell_float(f, s->load.valid, s->load.voltage_V, 3);
    cell_float(f, s->load.valid, s->load.current_mA, 1);
    cell_float(f, s->load.valid, s->load.power_mW, 1);
    cell_float(f, s->battery_valid, s->battery_V, 3);

    fprintf(f, ",%s,%s,%s,%s,%d,%d",
            protocol_battery_level_text(s->battery_level),
            protocol_switch_text(s->critical_load),
            protocol_switch_text(s->secondary_load),
            protocol_source_text(s->source),
            s->commands_valid ? 1 : 0, s->hw_enabled ? 1 : 0);
    cell_uint(f, s->fault_flags_valid, (unsigned long)s->fault_flags);

    /* fputc/fflush report errors such as "disk full" or a removed USB
     * stick; ferror() also catches failures of the fprintf calls above. */
    if (fputc('\n', f) == EOF || fflush(f) != 0 || ferror(f)) {
        clearerr(f);
        log->write_errors++;
        return false;
    }
    log->rows_written++;
    return true;
}

void logger_close(CsvLogger *log)
{
    if (log->file != NULL) {
        fclose(log->file);
    }
    log->file    = NULL;
    log->is_open = false;
}

void logger_default_path(char *out, size_t size, uint64_t wall_time_ms,
                         bool simulated)
{
    time_t     seconds = (time_t)(wall_time_ms / 1000u);
    struct tm *local = localtime(&seconds);
    char       stamp[32] = "unknown_time";

    if (local != NULL) {
        strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", local);
    }
    snprintf(out, size, "data/heliogrid_%s%s.csv", stamp,
             simulated ? "_SIM" : "");
}

bool logger_write_summary(const char *path, const SummaryRow *rows,
                          size_t row_count, bool simulated)
{
    FILE  *f = fopen(path, "w");
    size_t i;
    bool   ok;

    if (f == NULL) {
        return false;
    }
    fprintf(f, "metric,value,unit,data_source\n");
    for (i = 0; i < row_count; ++i) {
        if (rows[i].valid) {
            fprintf(f, "%s,%.3f,%s,%s\n", rows[i].metric, rows[i].value,
                    rows[i].unit, simulated ? "SIMULATED" : "DEVICE");
        } else {
            fprintf(f, "%s,,%s,%s\n", rows[i].metric, rows[i].unit,
                    simulated ? "SIMULATED" : "DEVICE");
        }
    }
    ok = (ferror(f) == 0);
    if (fclose(f) != 0) {
        ok = false;
    }
    return ok;
}
