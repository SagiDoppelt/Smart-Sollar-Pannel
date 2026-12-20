/**
 * @file    test_data.c
 * @brief   Data manager (timeline, restarts, wrap, gaps, link) and logger.
 *
 * Test CSV files are written to data/ with names starting "test_"; they
 * are removed again at the end of each test.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "data_manager.h"
#include "logger.h"
#include "parser.h"
#include "test_framework.h"

static TelemetrySample make_sample(uint32_t uptime, uint64_t host_ms)
{
    TelemetrySample s;
    parser_parse_telemetry(VALID_V1_LINE, &s);
    s.device_uptime_ms = uptime;
    s.host_time_ms = host_ms;
    return s;
}

static void test_dm_sequence_and_timeline(void)
{
    DataManager *dm = calloc(1, sizeof(*dm));
    TelemetrySample s;

    data_manager_init(dm, false);
    CHECK(!data_manager_state(dm)->has_sample);

    s = make_sample(10000, 1000);
    data_manager_accept_sample(dm, &s);
    CHECK(s.sequence == 1u);
    CHECK(!s.dt_valid);
    CHECK(s.timeline_ms == 10000u);

    s = make_sample(11000, 2000);
    data_manager_accept_sample(dm, &s);
    CHECK(s.sequence == 2u);
    CHECK(s.dt_valid && s.dt_ms == 1000u);
    CHECK(s.timeline_ms == 11000u);
    CHECK(s.segment == 0u);
    CHECK(data_manager_state(dm)->latest.sequence == 2u);
    CHECK(history_count(data_manager_history(dm)) == 2u);
    CHECK(!(s.status_flags & HG_STATUS_SIMULATED));
    free(dm);
}

static void test_dm_restart_wrap_gap(void)
{
    DataManager *dm = calloc(1, sizeof(*dm));
    TelemetrySample s;

    data_manager_init(dm, true);

    /* millis() near the top of its range, then wraps. */
    s = make_sample(0xFFFFFFFFu - 499u, 1000);   /* 4294966796 */
    data_manager_accept_sample(dm, &s);
    s = make_sample(500, 2000);                  /* +1000 ms across 2^32 */
    data_manager_accept_sample(dm, &s);
    CHECK(s.status_flags & HG_STATUS_UPTIME_WRAP);
    CHECK(s.dt_valid && s.dt_ms == 1000u);
    CHECK(s.segment == 0u);
    CHECK(data_manager_state(dm)->uptime_wraps == 1u);
    CHECK(s.status_flags & HG_STATUS_SIMULATED);

    /* Restart: uptime jumps back in the middle of the range. */
    s = make_sample(1500, 2000);
    data_manager_accept_sample(dm, &s);
    s = make_sample(800, 5000);        /* PC clock: 3 s later */
    data_manager_accept_sample(dm, &s);
    CHECK(s.status_flags & HG_STATUS_DEVICE_RESTART);
    CHECK(!s.dt_valid);
    CHECK(s.segment == 1u);
    CHECK(data_manager_state(dm)->device_restarts == 1u);
    {
        const TelemetrySample *prev = history_get(data_manager_history(dm), 2);
        CHECK(s.timeline_ms == prev->timeline_ms + 3000u);  /* monotonic */
    }

    /* Gap: 20 s without samples. */
    s = make_sample(1800, 6000);
    data_manager_accept_sample(dm, &s);
    CHECK(s.dt_valid);
    s = make_sample(21800, 26000);
    data_manager_accept_sample(dm, &s);
    CHECK(s.status_flags & HG_STATUS_GAP_BEFORE);
    CHECK(!s.dt_valid);
    CHECK(s.segment == 2u);
    CHECK(data_manager_state(dm)->gaps == 1u);
    free(dm);
}

static void test_dm_link_and_counters(void)
{
    DataManager *dm = calloc(1, sizeof(*dm));
    TelemetrySample s;

    data_manager_init(dm, false);
    data_manager_update_link(dm, false, 0);
    CHECK(data_manager_state(dm)->link == HG_LINK_DISCONNECTED);
    data_manager_update_link(dm, true, 0);
    CHECK(data_manager_state(dm)->link == HG_LINK_WAITING);

    s = make_sample(1000, 10000);
    data_manager_accept_sample(dm, &s);
    data_manager_update_link(dm, true, 10500);
    CHECK(data_manager_state(dm)->link == HG_LINK_ONLINE);
    data_manager_update_link(dm, true, 10000 + HG_STALE_TIMEOUT_MS + 1u);
    CHECK(data_manager_state(dm)->link == HG_LINK_STALE);

    data_manager_record_line(dm, HG_LINE_COMMENT);
    data_manager_record_line(dm, HG_LINE_TELEMETRY_V1);
    data_manager_record_reject(dm, HG_PARSE_ERR_RANGE);
    data_manager_record_reject(dm, HG_PARSE_ERR_RANGE);
    CHECK(data_manager_state(dm)->comm.lines_total == 2u);
    CHECK(data_manager_state(dm)->comm.lines_other == 1u);
    CHECK(data_manager_state(dm)->comm.lines_rejected == 2u);
    CHECK(data_manager_state(dm)->comm.reject_reason[HG_PARSE_ERR_RANGE] == 2u);
    CHECK(strstr(data_manager_state(dm)->last_error, "range") != NULL);

    data_manager_record_header(dm, false);
    CHECK(data_manager_state(dm)->header_seen && !data_manager_state(dm)->header_matches);
    free(dm);
}

/* ---------------------------------------------------------------------- */

static int count_lines(const char *path)
{
    FILE *f = fopen(path, "r");
    int n = 0, c;
    if (f == NULL) return -1;
    while ((c = fgetc(f)) != EOF) if (c == '\n') n++;
    fclose(f);
    return n;
}

static void test_logger_create_append_refuse(void)
{
    const char *path = "data/test_logger.csv";
    CsvLogger log;
    TelemetrySample s = make_sample(1000, 1797765271936ULL);
    char err[256];
    char first[2048];
    FILE *f;

    remove(path);
    logger_init(&log);
    CHECK(logger_open(&log, path, true, err, sizeof(err)));
    s.status_flags |= HG_STATUS_SIMULATED;
    s.solar.valid = false;   /* must become empty cells */
    CHECK(logger_write_sample(&log, &s));
    CHECK(log.rows_written == 1u);
    logger_close(&log);
    logger_close(&log);  /* twice is safe */
    CHECK(count_lines(path) == 2);

    f = fopen(path, "r");
    CHECK(f != NULL);
    if (f != NULL) {
        CHECK(fgets(first, sizeof(first), f) != NULL);
        CHECK(strncmp(first, logger_sample_header(), strlen(logger_sample_header())) == 0);
        CHECK(fgets(first, sizeof(first), f) != NULL);
        CHECK(strstr(first, ",SIMULATED,") != NULL);
        CHECK(strstr(first, ",,,,") != NULL);  /* solar V, I, P empty */
        CHECK(strstr(first, ",NORM,ON,OFF,SOLAR,1,0") != NULL);
        fclose(f);
    }

    /* Re-open the same file: rows are appended, header not repeated. */
    CHECK(logger_open(&log, path, true, err, sizeof(err)));
    CHECK(logger_write_sample(&log, &s));
    logger_close(&log);
    CHECK(count_lines(path) == 3);

    /* A file with another format is never touched. */
    f = fopen(path, "w");
    if (f != NULL) { fputs("something,else\n1,2\n", f); fclose(f); }
    CHECK(!logger_open(&log, path, false, err, sizeof(err)));
    CHECK(strstr(err, "different format") != NULL);
    CHECK(count_lines(path) == 2);
    remove(path);

    /* Folder that does not exist. */
    CHECK(!logger_open(&log, "no_such_folder/x.csv", false, err, sizeof(err)));
    CHECK(!logger_write_sample(&log, &s));
}

static void test_logger_summary_and_default_path(void)
{
    const char *path = "data/test_summary.csv";
    const SummaryRow rows[] = {
        {"solar_energy", 12.5, "mWh", true},
        {"tracking_gain", 0.0, "%", false},
    };
    char buf[256];
    FILE *f;

    CHECK(logger_write_summary(path, rows, 2, true));
    f = fopen(path, "r");
    CHECK(f != NULL);
    if (f != NULL) {
        CHECK(fgets(buf, sizeof(buf), f) && strncmp(buf, "metric,value,unit", 17) == 0);
        CHECK(fgets(buf, sizeof(buf), f) && strcmp(buf, "solar_energy,12.500,mWh,SIMULATED\n") == 0);
        CHECK(fgets(buf, sizeof(buf), f) && strcmp(buf, "tracking_gain,,%,SIMULATED\n") == 0);
        fclose(f);
    }
    remove(path);

    logger_default_path(buf, sizeof(buf), 1797765271936ULL, true);
    CHECK(strncmp(buf, "data/heliogrid_", 15) == 0);
    CHECK(strstr(buf, "_SIM.csv") != NULL);
}

void run_data_tests(void)
{
    RUN(test_dm_sequence_and_timeline);
    RUN(test_dm_restart_wrap_gap);
    RUN(test_dm_link_and_counters);
    RUN(test_logger_create_append_refuse);
    RUN(test_logger_summary_and_default_path);
}
