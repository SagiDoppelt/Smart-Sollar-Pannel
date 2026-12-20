/**
 * @file    logger.h
 * @brief   Data Management Layer: CSV files.
 *
 * Sample log: one row per valid sample. Column names carry their units
 * (e.g. "solar_power_mW"). A missing measurement is an EMPTY cell, never 0,
 * so spreadsheet averages skip it. The "data_source" column says
 * SIMULATED or DEVICE on every row, so simulated data can never be mistaken
 * for real measurements.
 *
 * Existing files: if the file already exists with exactly the same header,
 * new rows are appended. If it exists with a different header, opening
 * fails instead of mixing two formats in one file.
 *
 * Ownership: the caller owns the CsvLogger. logger_open() acquires a FILE*
 * that logger_close() releases (safe to call twice). Every row is flushed,
 * so a crash or a pulled plug loses at most the row being written.
 */
#ifndef HG_LOGGER_H
#define HG_LOGGER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "config.h"
#include "system_state.h"

/* Column names that other modules (the baseline loader) look up. */
#define HG_COL_TIMELINE     "timeline_ms"
#define HG_COL_SEGMENT      "segment"
#define HG_COL_SOLAR_POWER  "solar_power_mW"
#define HG_COL_DATA_SOURCE  "data_source"

typedef struct {
    FILE    *file;
    char     path[HG_PATH_MAX];
    bool     is_open;
    bool     simulated;
    uint32_t rows_written;
    uint32_t write_errors;
} CsvLogger;

void logger_init(CsvLogger *log);

/** Opens (or appends to) a sample log. On failure writes a reason into
 *  error (if not NULL) and returns false; the program can run without it. */
bool logger_open(CsvLogger *log, const char *path, bool simulated,
                 char *error, size_t error_size);

/** Writes one sample row. @return false on a write error (counted). */
bool logger_write_sample(CsvLogger *log, const TelemetrySample *sample);

void logger_close(CsvLogger *log);

/** The header line of the sample log (without newline). */
const char *logger_sample_header(void);

/** Builds "data/heliogrid_YYYYMMDD_HHMMSS.csv" from the given wall time. */
void logger_default_path(char *out, size_t size, uint64_t wall_time_ms,
                         bool simulated);

/** One "metric,value,unit" row for the summary file. */
typedef struct {
    const char *metric;
    double      value;
    const char *unit;
    bool        valid;  /* false -> empty value cell */
} SummaryRow;

/** Writes a small summary CSV (overwrites the file). */
bool logger_write_summary(const char *path, const SummaryRow *rows,
                          size_t row_count, bool simulated);

#endif /* HG_LOGGER_H */
