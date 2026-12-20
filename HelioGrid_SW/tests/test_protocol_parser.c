/**
 * @file    test_protocol_parser.c
 * @brief   Protocol (classification, commands, formatting) and parser.
 */
#include <string.h>

#include "config.h"
#include "parser.h"
#include "protocol.h"
#include "test_framework.h"

static void test_classify(void)
{
    CHECK(protocol_classify_line("") == HG_LINE_EMPTY);
    CHECK(protocol_classify_line(NULL) == HG_LINE_EMPTY);
    CHECK(protocol_classify_line(VALID_V1_LINE) == HG_LINE_TELEMETRY_V1);
    CHECK(protocol_classify_line("HGX,2,1,2") == HG_LINE_TELEMETRY_V2);
    CHECK(protocol_classify_line("#HG,uptime_ms") == HG_LINE_HEADER);
    CHECK(protocol_classify_line("# HelioGrid started") == HG_LINE_COMMENT);
    CHECK(protocol_classify_line("PONG") == HG_LINE_PONG);
    CHECK(protocol_classify_line("ERR unknown command") == HG_LINE_DEVICE_ERROR);
    CHECK(protocol_classify_line("hello") == HG_LINE_UNKNOWN);
    CHECK(protocol_classify_line("HGfoo") == HG_LINE_UNKNOWN);
}

static void test_header_and_commands(void)
{
    char out[16];
    CHECK(protocol_header_matches(protocol_expected_header()));
    CHECK(!protocol_header_matches("#HG,uptime_ms,ldr0"));
    CHECK(!protocol_header_matches(NULL));
    CHECK(protocol_format_command(HG_CMD_PING, out, sizeof(out)) == 5u);
    CHECK(strcmp(out, "PING\n") == 0);
    CHECK(protocol_format_command(HG_CMD_HEADER, out, sizeof(out)) == 7u);
    CHECK(protocol_format_command(HG_CMD_STATUS, out, 4) == 0u);  /* too small */
}

static void test_parse_valid_v1(void)
{
    TelemetrySample s;
    CHECK(parser_parse_telemetry(VALID_V1_LINE, &s) == HG_PARSE_OK);
    CHECK(s.protocol_version == 1u);
    CHECK(!s.sequence_from_fw);
    CHECK(s.device_uptime_ms == 12345u);
    CHECK(s.ldr_valid && s.ldr[0] == 500u && s.ldr[3] == 505u);
    CHECK(s.horizontal.pid.error_valid);
    CHECK_NEAR(s.horizontal.pid.error_pct, 4.0, 1e-6);
    CHECK_NEAR(s.vertical.pid.error_pct, -3.0, 1e-6);
    CHECK(!s.horizontal.pid.output_valid);       /* v1 has no PID output */
    CHECK_NEAR(s.horizontal.command_deg, 92.0, 1e-6);
    CHECK(s.servos_enabled);
    CHECK(s.solar.valid);
    CHECK_NEAR(s.solar.voltage_V, 6.0, 1e-6);    /* mV -> V */
    CHECK_NEAR(s.solar.current_mA, 150.0, 1e-6);
    CHECK_NEAR(s.solar.power_mW, 900.0, 1e-6);
    CHECK_NEAR(s.load.voltage_V, 3.7, 1e-6);
    CHECK(s.battery_valid);
    CHECK_NEAR(s.battery_V, 3.7, 1e-6);
    CHECK(s.battery_level == HG_BATTERY_NORMAL);
    CHECK(s.critical_load == HG_SWITCH_ON);
    CHECK(s.secondary_load == HG_SWITCH_OFF);
    CHECK(s.source == HG_SOURCE_SOLAR);
    CHECK(s.commands_valid);
    CHECK(!s.hw_enabled);
    CHECK(s.status_flags & HG_STATUS_FW_MOCK);
}

static void test_parse_missing_measurements(void)
{
    TelemetrySample s;
    const char *line =
        "HG,5000,NA,NA,NA,NA,NA,NA,90,NA,0,NA,NA,NA,3700,0,0,3700,LOW,ON,OFF,BATT,1,1";
    CHECK(parser_parse_telemetry(line, &s) == HG_PARSE_OK);
    CHECK(!s.ldr_valid);
    CHECK(!s.horizontal.pid.error_valid && !s.vertical.pid.error_valid);
    CHECK(s.horizontal.command_valid && !s.vertical.command_valid);
    CHECK(!s.solar.valid);
    CHECK(s.load.valid);
    CHECK_NEAR(s.load.power_mW, 0.0, 1e-9);  /* a REAL zero, still valid */
    CHECK(s.battery_level == HG_BATTERY_LOW);
    CHECK(!(s.status_flags & HG_STATUS_FW_MOCK));
}

/** Builds VALID_V1_LINE with token number index replaced by value. */
static void replace_token(char *out, size_t size, int index, const char *value)
{
    char copy[300];
    char *tokens[40];
    int n = 0, i;
    char *p;
    snprintf(copy, sizeof(copy), "%s", VALID_V1_LINE);
    tokens[n++] = copy;
    for (p = copy; *p; ++p) {
        if (*p == ',') { *p = '\0'; tokens[n++] = p + 1; }
    }
    out[0] = '\0';
    for (i = 0; i < n; ++i) {
        strncat(out, i == index ? value : tokens[i], size - strlen(out) - 1u);
        if (i + 1 < n) strncat(out, ",", size - strlen(out) - 1u);
    }
}

static HgParseResult parse_with(int index, const char *value)
{
    char line[300];
    TelemetrySample s;
    replace_token(line, sizeof(line), index, value);
    return parser_parse_telemetry(line, &s);
}

static void test_parse_rejects_bad_input(void)
{
    TelemetrySample s;
    char line[400];

    CHECK(parser_parse_telemetry(NULL, &s) == HG_PARSE_ERR_NULL);
    CHECK(parser_parse_telemetry(VALID_V1_LINE, NULL) == HG_PARSE_ERR_NULL);

    memset(line, '1', 300); line[0] = 'H'; line[1] = 'G'; line[2] = ','; line[300] = '\0';
    CHECK(parser_parse_telemetry(line, &s) == HG_PARSE_ERR_TOO_LONG);

    snprintf(line, sizeof(line), "%s", VALID_V1_LINE);
    line[10] = '\x07';
    CHECK(parser_parse_telemetry(line, &s) == HG_PARSE_ERR_BAD_CHARACTER);
    line[10] = (char)0xC3;  /* non-ASCII byte */
    CHECK(parser_parse_telemetry(line, &s) == HG_PARSE_ERR_BAD_CHARACTER);

    CHECK(parser_parse_telemetry("XG,1,2,3", &s) == HG_PARSE_ERR_PREFIX);
    CHECK(parser_parse_telemetry("HG,1,2,3", &s) == HG_PARSE_ERR_FIELD_COUNT);
    snprintf(line, sizeof(line), "%s,1", VALID_V1_LINE);   /* one too many */
    CHECK(parser_parse_telemetry(line, &s) == HG_PARSE_ERR_FIELD_COUNT);
    snprintf(line, sizeof(line), "%s", VALID_V1_LINE);
    line[strlen(line) - 2] = '\0';                         /* one too few */
    CHECK(parser_parse_telemetry(line, &s) == HG_PARSE_ERR_FIELD_COUNT);

    CHECK(parse_with(2, "") == HG_PARSE_ERR_EMPTY_FIELD);
    CHECK(parse_with(1, "12a") == HG_PARSE_ERR_NUMBER);
    CHECK(parse_with(1, "+12") == HG_PARSE_ERR_NUMBER);
    CHECK(parse_with(1, " 12") == HG_PARSE_ERR_NUMBER);
    CHECK(parse_with(1, "-5") == HG_PARSE_ERR_RANGE);           /* uptime < 0 */
    CHECK(parse_with(1, "4294967296") == HG_PARSE_ERR_RANGE);   /* > uint32 */
    CHECK(parse_with(1, "99999999999999999999999") == HG_PARSE_ERR_NUMBER);
    CHECK(parse_with(1, "NA") == HG_PARSE_ERR_NUMBER);          /* required */
    CHECK(parse_with(2, "1024") == HG_PARSE_ERR_RANGE);         /* LDR max */
    CHECK(parse_with(6, "101") == HG_PARSE_ERR_RANGE);          /* error % */
    CHECK(parse_with(8, "181") == HG_PARSE_ERR_RANGE);          /* angle */
    CHECK(parse_with(10, "2") == HG_PARSE_ERR_RANGE);           /* flag */
    CHECK(parse_with(18, "MAYBE") == HG_PARSE_ERR_WORD);
    CHECK(parse_with(21, "WIND") == HG_PARSE_ERR_WORD);
    CHECK(parse_with(11, "NA") == HG_PARSE_ERR_INCONSISTENT);   /* half solar */
    CHECK(parse_with(3, "NA") == HG_PARSE_ERR_INCONSISTENT);    /* 1 LDR NA */
    CHECK(parse_with(1, "4294967295") == HG_PARSE_OK);          /* max uptime */
}

static void test_parse_failure_keeps_output(void)
{
    TelemetrySample before, s;
    memset(&s, 0xAB, sizeof(s));
    before = s;
    CHECK(parser_parse_telemetry("HG,1,2,garbage", &s) != HG_PARSE_OK);
    CHECK(memcmp(&before, &s, sizeof(s)) == 0);
}

static void test_format_roundtrip_v1_and_v2(void)
{
    TelemetrySample in, out;
    char line[HG_LINE_MAX + 1];
    size_t len;

    CHECK(parser_parse_telemetry(VALID_V1_LINE, &in) == HG_PARSE_OK);
    len = protocol_format_sample(&in, HG_PROTOCOL_V1, line, sizeof(line));
    CHECK(len > 0u);
    CHECK(strcmp(line, VALID_V1_LINE) == 0);  /* exact firmware format */

    in.sequence = 77;
    in.horizontal.pid.output_valid = true;
    in.horizontal.pid.output_deg = 0.25f;
    in.vertical.pid.output_valid = false;
    in.fault_flags_valid = true;
    in.fault_flags = 5;
    len = protocol_format_sample(&in, HG_PROTOCOL_V2_PROVISIONAL, line, sizeof(line));
    CHECK(len > 0u);
    CHECK(parser_parse_telemetry(line, &out) == HG_PARSE_OK);
    CHECK(out.protocol_version == 2u);
    CHECK(out.sequence_from_fw && out.sequence == 77u);
    CHECK(out.horizontal.pid.output_valid);
    CHECK_NEAR(out.horizontal.pid.output_deg, 0.25, 1e-6);
    CHECK(!out.vertical.pid.output_valid);
    CHECK(out.fault_flags_valid && out.fault_flags == 5u);
    CHECK(out.status_flags & HG_STATUS_EXTENDED);

    /* Wrong version number and too small buffers. */
    CHECK(parser_parse_telemetry("HGX,3,1,1", &out) == HG_PARSE_ERR_VERSION);
    CHECK(protocol_format_sample(&in, HG_PROTOCOL_V1, line, 10) == 0u);
    CHECK(line[0] == '\0');
    CHECK(protocol_format_sample(&in, 9, line, sizeof(line)) == 0u);
}

static void test_format_invalid_becomes_na(void)
{
    TelemetrySample s;
    char line[HG_LINE_MAX + 1];
    memset(&s, 0, sizeof(s));
    s.device_uptime_ms = 1;
    protocol_format_sample(&s, HG_PROTOCOL_V1, line, sizeof(line));
    CHECK(strcmp(line, "HG,1,NA,NA,NA,NA,NA,NA,NA,NA,0,NA,NA,NA,NA,NA,NA,NA,NA,NA,NA,NA,0,0") == 0);
    CHECK(parser_parse_telemetry(line, &s) == HG_PARSE_OK);
}

void run_protocol_parser_tests(void)
{
    RUN(test_classify);
    RUN(test_header_and_commands);
    RUN(test_parse_valid_v1);
    RUN(test_parse_missing_measurements);
    RUN(test_parse_rejects_bad_input);
    RUN(test_parse_failure_keeps_output);
    RUN(test_format_roundtrip_v1_and_v2);
    RUN(test_format_invalid_becomes_na);
}
