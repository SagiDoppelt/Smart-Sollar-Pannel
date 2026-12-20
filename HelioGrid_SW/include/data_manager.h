/**
 * @file    data_manager.h
 * @brief   Data Management Layer: owns the system state and the history.
 *
 * Responsibilities:
 *  - keep the latest VALID sample (invalid lines never reach this module);
 *  - give every sample a sequence number (the v1 firmware sends none);
 *  - build a continuous "timeline" from the Arduino's millis() that
 *    survives the 49.7-day wraparound and Arduino restarts;
 *  - mark restarts and long gaps, and start a new "segment" after them, so
 *    that the analysis modules never integrate across missing data;
 *  - count received / rejected lines for the dashboard;
 *  - track the link state (online, stale, disconnected).
 *
 * Ownership: the Application owns one DataManager. Other modules receive
 * "const" pointers to its state and history and must not modify them.
 */
#ifndef HG_DATA_MANAGER_H
#define HG_DATA_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

#include "buffer.h"
#include "parser.h"
#include "protocol.h"
#include "system_state.h"

typedef struct {
    SystemState   state;
    HistoryBuffer history;
    uint32_t      next_sequence;    /* PC-side sequence for v1 lines      */
    bool          have_previous;
    uint32_t      prev_uptime_ms;
    uint64_t      prev_timeline_ms;
    uint64_t      prev_host_ms;
    uint32_t      segment;
} DataManager;

void data_manager_init(DataManager *dm, bool simulated);

/** Accepts a sample that passed the parser.
 *  The caller must set sample->host_time_ms first. This function completes
 *  the sample (sequence, timeline_ms, segment, dt_ms, status flags), stores
 *  it as the latest state and in the history. The completed sample is left
 *  in *sample so the caller can log and analyse exactly the same data. */
void data_manager_accept_sample(DataManager *dm, TelemetrySample *sample);

/** Counts a complete line of any type (called for every line). */
void data_manager_record_line(DataManager *dm, HgLineType type);

/** Counts a rejected telemetry line and remembers why. */
void data_manager_record_reject(DataManager *dm, HgParseResult reason);

/** Records whether the firmware's "#HG," header matched the expected one. */
void data_manager_record_header(DataManager *dm, bool matches);

void data_manager_record_bytes(DataManager *dm, uint64_t count);
void data_manager_record_overflow(DataManager *dm, uint32_t rx_bytes_lost,
                                  uint32_t lines_too_long);
void data_manager_record_serial_error(DataManager *dm, const char *message);
void data_manager_record_reconnect(DataManager *dm);

/** Recomputes the link state from "is the port open" and the time of the
 *  last valid sample. Call once per application loop. */
void data_manager_update_link(DataManager *dm, bool port_open,
                              uint64_t now_ms);

const SystemState   *data_manager_state(const DataManager *dm);
const HistoryBuffer *data_manager_history(const DataManager *dm);

const char *data_manager_link_text(HgLinkState link);

#endif /* HG_DATA_MANAGER_H */
