/**
 * @file    protocol.h
 * @brief   Communication Layer: the telemetry contract with the firmware.
 *
 * The full contract is documented in docs/protocol.md. In short:
 *
 *  Firmware -> PC, one ASCII line per second, ending with "\n":
 *    "HG,<23 comma separated values>"   protocol version 1 = the format the
 *                                       firmware (Telemetry.cpp) sends today
 *    "#HG,<23 field names>"             header line (names the fields)
 *    "# <text>"                         comment / start-up message
 *    "PONG"                             answer to PING
 *    "ERR <text>"                       command error
 *    "HGX,2,<seq>,<23 values>,<3 more>" PROVISIONAL extended format, NOT yet
 *                                       sent by the firmware (see docs)
 *  A missing measurement is sent as "NA", never as 0.
 *
 *  PC -> Firmware: "PING\n", "STATUS\n", "HEADER\n", "HELP\n".
 *
 * Raw C structs are never sent over the UART: the text format is
 * independent of compiler padding and byte order, and readable by a human
 * in any serial monitor.
 */
#ifndef HG_PROTOCOL_H
#define HG_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "system_state.h"

#define HG_PROTOCOL_V1            1u   /* firmware format, "HG,"            */
#define HG_PROTOCOL_V2_PROVISIONAL 2u  /* extended format, "HGX,2,"         */

#define HG_V1_PREFIX   "HG"
#define HG_V2_PREFIX   "HGX"
#define HG_HEADER_PREFIX "#HG,"

/** The 23 data fields shared by both formats, in transmission order. */
typedef enum {
    HG_F_UPTIME_MS = 0,
    HG_F_LDR0, HG_F_LDR1, HG_F_LDR2, HG_F_LDR3,
    HG_F_PAN_ERR_PCT, HG_F_TILT_ERR_PCT,
    HG_F_PAN_CMD_DEG, HG_F_TILT_CMD_DEG,
    HG_F_SERVOS_ON,
    HG_F_SOLAR_MV, HG_F_SOLAR_MA, HG_F_SOLAR_MW,
    HG_F_LOAD_MV, HG_F_LOAD_MA, HG_F_LOAD_MW,
    HG_F_BAT_MV, HG_F_BAT_LEVEL,
    HG_F_CRIT_LOAD, HG_F_SEC_LOAD, HG_F_SOURCE,
    HG_F_CMD_VALID, HG_F_HW_ENABLED,
    HG_DATA_FIELD_COUNT              /* = 23 */
} HgDataField;

/** Extra fields that only the provisional v2 format carries. */
typedef enum {
    HG_X_PAN_PID_OUT = 0,  /* degrees per update, decimal */
    HG_X_TILT_PID_OUT,
    HG_X_FAULT_FLAGS,      /* 0..65535, bit meanings not defined yet */
    HG_EXTRA_FIELD_COUNT   /* = 3 */
} HgExtraField;

/* Total comma separated tokens, prefix included. */
#define HG_V1_TOKEN_COUNT (1 + HG_DATA_FIELD_COUNT)                       /* 24 */
#define HG_V2_TOKEN_COUNT (3 + HG_DATA_FIELD_COUNT + HG_EXTRA_FIELD_COUNT) /* 29 */
#define HG_V1_DATA_OFFSET 1  /* token index of the first data field */
#define HG_V2_DATA_OFFSET 3  /* after "HGX", version, sequence     */

#define HG_NA_TEXT "NA"

typedef enum {
    HG_LINE_EMPTY = 0,
    HG_LINE_TELEMETRY_V1,   /* starts with "HG,"  */
    HG_LINE_TELEMETRY_V2,   /* starts with "HGX," */
    HG_LINE_HEADER,         /* starts with "#HG," */
    HG_LINE_COMMENT,        /* any other line starting with '#' */
    HG_LINE_PONG,
    HG_LINE_DEVICE_ERROR,   /* starts with "ERR"  */
    HG_LINE_UNKNOWN
} HgLineType;

typedef enum {
    HG_CMD_PING = 0,
    HG_CMD_STATUS,
    HG_CMD_HEADER,
    HG_CMD_HELP
} HgCommand;

/** Decides what kind of line this is by looking at its start only. */
HgLineType protocol_classify_line(const char *line);
const char *protocol_line_type_name(HgLineType type);

/** The header line the PC expects from the firmware (without "\n"). */
const char *protocol_expected_header(void);

/** @return true when a "#HG," line lists exactly the expected fields. */
bool protocol_header_matches(const char *line);

/** Writes e.g. "PING\n" into out. @return length, or 0 if out is too small. */
size_t protocol_format_command(HgCommand command, char *out, size_t capacity);

/** Message assembly for transmission (used by the simulator): turns a sample
 *  into one protocol line (WITHOUT "\n"). Invalid measurements become "NA".
 *  @return length written, or 0 when the version is unknown or out is too
 *          small (out is then an empty string). */
size_t protocol_format_sample(const TelemetrySample *sample, uint8_t version,
                              char *out, size_t capacity);

/* Text <-> enum conversion for the word-valued fields.
 * Each parse function returns false for an unknown word. */
bool protocol_parse_battery_level(const char *text, HgBatteryLevel *out);
bool protocol_parse_switch(const char *text, HgSwitchState *out);
bool protocol_parse_source(const char *text, HgPowerSource *out);
const char *protocol_battery_level_text(HgBatteryLevel level);
const char *protocol_switch_text(HgSwitchState state);
const char *protocol_source_text(HgPowerSource source);

#endif /* HG_PROTOCOL_H */
