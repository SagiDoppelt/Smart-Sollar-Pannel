/**
 * @file    parser.h
 * @brief   Communication Layer: converts one complete telemetry line into a
 *          TelemetrySample, with full validation.
 *
 * Checks, in order:
 *   1. pointer and length (at most HG_LINE_MAX characters)
 *   2. characters (printable ASCII only: catches line noise / binary junk)
 *   3. prefix ("HG" or "HGX") and protocol version
 *   4. field count (24 for v1, 29 for v2), no empty fields
 *   5. every number: complete, no overflow, inside its physical range
 *   6. every word: one of the known values
 *   7. consistency: a group (4 LDRs, one INA219 channel) is either fully
 *      present or fully "NA"; anything else means a corrupted line
 *
 * Safety guarantee: the output sample is written ONLY when the result is
 * HG_PARSE_OK. A bad line therefore never overwrites good data.
 */
#ifndef HG_PARSER_H
#define HG_PARSER_H

#include "system_state.h"

typedef enum {
    HG_PARSE_OK = 0,
    HG_PARSE_ERR_NULL,          /* NULL pointer                         */
    HG_PARSE_ERR_TOO_LONG,      /* longer than HG_LINE_MAX              */
    HG_PARSE_ERR_BAD_CHARACTER, /* non-printable byte                   */
    HG_PARSE_ERR_PREFIX,        /* not an "HG," / "HGX," line           */
    HG_PARSE_ERR_VERSION,       /* unsupported protocol version         */
    HG_PARSE_ERR_FIELD_COUNT,   /* too few / too many fields            */
    HG_PARSE_ERR_EMPTY_FIELD,   /* ",," somewhere                       */
    HG_PARSE_ERR_NUMBER,        /* not a number / overflow / required NA*/
    HG_PARSE_ERR_RANGE,         /* number outside its valid range       */
    HG_PARSE_ERR_WORD,          /* unknown word, e.g. "MAYBE"           */
    HG_PARSE_ERR_INCONSISTENT,  /* half of a group missing              */
    HG_PARSE_RESULT_END
} HgParseResult;

/* system_state.h sizes its statistics array without including this file;
 * this check makes the compiler stop if the two numbers ever disagree. */
_Static_assert(HG_PARSE_RESULT_END == HG_PARSE_RESULT_COUNT,
               "update HG_PARSE_RESULT_COUNT in system_state.h");

/** Parses a v1 ("HG,") or provisional v2 ("HGX,") telemetry line.
 *  Fills only the fields the line carries; the data manager later fills
 *  sequence (for v1), timeline, segment, dt and status flags.
 *  host_time_ms is left 0 for the caller to set. */
HgParseResult parser_parse_telemetry(const char *line, TelemetrySample *out);

const char *parser_result_text(HgParseResult result);

#endif /* HG_PARSER_H */
