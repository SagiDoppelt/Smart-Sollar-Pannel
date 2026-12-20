/**
 * @file    data_manager.c
 * @brief   System state, history, timeline and link state.
 *
 * The timeline, explained:
 *   The Arduino sends millis() ("uptime"). It has two problems:
 *     a) after 2^32 ms (~49.7 days) it wraps from 4294967295 back to 0;
 *     b) after a reset (power, USB re-open, brown-out) it starts at 0 again.
 *   Both look like "time went backwards". We tell them apart:
 *     - previous value close to the top AND new value close to 0 -> wrap.
 *       Unsigned subtraction (new - prev) then still gives the right elapsed
 *       time, because uint32_t arithmetic is modulo 2^32.
 *     - any other backwards jump -> restart. The real elapsed time is
 *       unknown on the device clock, so the PC clock is used instead and a
 *       new segment begins.
 *   timeline_ms only ever increases, so graphs and durations stay simple.
 */
#include "data_manager.h"

#include <stdio.h>
#include <string.h>

#include "config.h"

void data_manager_init(DataManager *dm, bool simulated)
{
    memset(dm, 0, sizeof(*dm));
    history_init(&dm->history);
    dm->state.simulated = simulated;
    dm->state.link      = HG_LINK_DISCONNECTED;
    dm->next_sequence   = 1;
}

void data_manager_accept_sample(DataManager *dm, TelemetrySample *s)
{
    if (s->sequence_from_fw == false) {
        s->sequence = dm->next_sequence;
    }
    dm->next_sequence++;
    if (dm->state.simulated) {
        s->status_flags |= HG_STATUS_SIMULATED;
    }

    if (!dm->have_previous) {
        /* First sample of the session. */
        s->timeline_ms = s->device_uptime_ms;
        s->segment     = dm->segment;
        s->dt_ms       = 0;
        s->dt_valid    = false;
    } else {
        const uint32_t prev = dm->prev_uptime_ms;
        const uint32_t now  = s->device_uptime_ms;
        uint64_t delta_ms;
        bool     continuous = true;

        if (now >= prev) {
            delta_ms = (uint64_t)(now - prev);
        } else if (prev >= (uint32_t)(0xFFFFFFFFu - HG_UPTIME_WRAP_WINDOW_MS) &&
                   now <= HG_UPTIME_WRAP_WINDOW_MS) {
            /* Wraparound: modulo-2^32 subtraction gives the true gap. */
            delta_ms = (uint64_t)(uint32_t)(now - prev);
            s->status_flags |= HG_STATUS_UPTIME_WRAP;
            dm->state.uptime_wraps++;
        } else {
            /* Restart: use the PC clock for the elapsed time. */
            delta_ms = (s->host_time_ms > dm->prev_host_ms)
                           ? s->host_time_ms - dm->prev_host_ms
                           : 1u;
            s->status_flags |= HG_STATUS_DEVICE_RESTART;
            dm->state.device_restarts++;
            continuous = false;
        }

        if (continuous && delta_ms > HG_MAX_INTEGRATION_GAP_MS) {
            /* Samples were lost (or the PC was disconnected for a while). */
            s->status_flags |= HG_STATUS_GAP_BEFORE;
            dm->state.gaps++;
            continuous = false;
        }

        if (!continuous) {
            dm->segment++;
        }
        s->timeline_ms = dm->prev_timeline_ms + delta_ms;
        s->segment     = dm->segment;
        s->dt_ms       = (delta_ms > 0xFFFFFFFFu) ? 0xFFFFFFFFu : (uint32_t)delta_ms;
        s->dt_valid    = continuous;
    }

    dm->have_previous    = true;
    dm->prev_uptime_ms   = s->device_uptime_ms;
    dm->prev_timeline_ms = s->timeline_ms;
    dm->prev_host_ms     = s->host_time_ms;

    dm->state.latest             = *s;
    dm->state.has_sample         = true;
    dm->state.last_valid_host_ms = s->host_time_ms;
    dm->state.comm.lines_telemetry++;
    history_push(&dm->history, s);
}

void data_manager_record_line(DataManager *dm, HgLineType type)
{
    dm->state.comm.lines_total++;
    if (type != HG_LINE_TELEMETRY_V1 && type != HG_LINE_TELEMETRY_V2) {
        dm->state.comm.lines_other++;
    }
}

void data_manager_record_reject(DataManager *dm, HgParseResult reason)
{
    dm->state.comm.lines_rejected++;
    if ((int)reason >= 0 && (int)reason < HG_PARSE_RESULT_COUNT) {
        dm->state.comm.reject_reason[reason]++;
    }
    snprintf(dm->state.last_error, sizeof(dm->state.last_error),
             "rejected line: %s", parser_result_text(reason));
}

void data_manager_record_header(DataManager *dm, bool matches)
{
    dm->state.header_seen    = true;
    dm->state.header_matches = matches;
    if (!matches) {
        snprintf(dm->state.last_error, sizeof(dm->state.last_error),
                 "firmware header differs from expected: check versions");
    }
}

void data_manager_record_bytes(DataManager *dm, uint64_t count)
{
    dm->state.comm.bytes_received += count;
}

void data_manager_record_overflow(DataManager *dm, uint32_t rx_bytes_lost,
                                  uint32_t lines_too_long)
{
    dm->state.comm.rx_overflow_bytes += rx_bytes_lost;
    dm->state.comm.lines_too_long    += lines_too_long;
}

void data_manager_record_serial_error(DataManager *dm, const char *message)
{
    dm->state.comm.serial_errors++;
    snprintf(dm->state.last_error, sizeof(dm->state.last_error), "%s",
             message != NULL ? message : "serial error");
}

void data_manager_record_reconnect(DataManager *dm)
{
    dm->state.comm.reconnects++;
}

void data_manager_update_link(DataManager *dm, bool port_open, uint64_t now_ms)
{
    if (!port_open) {
        dm->state.link = HG_LINK_DISCONNECTED;
    } else if (!dm->state.has_sample) {
        dm->state.link = HG_LINK_WAITING;
    } else if (now_ms > dm->state.last_valid_host_ms &&
               now_ms - dm->state.last_valid_host_ms > HG_STALE_TIMEOUT_MS) {
        dm->state.link = HG_LINK_STALE;
    } else {
        dm->state.link = HG_LINK_ONLINE;
    }
}

const SystemState *data_manager_state(const DataManager *dm)
{
    return &dm->state;
}

const HistoryBuffer *data_manager_history(const DataManager *dm)
{
    return &dm->history;
}

const char *data_manager_link_text(HgLinkState link)
{
    switch (link) {
    case HG_LINK_DISCONNECTED: return "DISCONNECTED";
    case HG_LINK_WAITING:      return "WAITING FOR DATA";
    case HG_LINK_ONLINE:       return "ONLINE";
    case HG_LINK_STALE:        return "STALE (no new data)";
    }
    return "?";
}
