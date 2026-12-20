/**
 * @file    test_fw_sw_link.cpp
 * @brief   FW <-> SW compatibility tests: the REAL firmware Telemetry code
 *          produces the bytes, the REAL PC parser / pipeline consumes them.
 *
 * Both sides are linked into one program:
 *   firmware C++  (HelioGrid .cpp + mocks)  -> Serial output string
 *   PC software C (HelioGrid_SW/src .c)     -> protocol, parser, app
 * so a change on either side that breaks the protocol fails here, without
 * an Arduino. The PC headers are wrapped in namespace `sw` because both
 * projects have a type called SystemState.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include "Arduino.h"
#include "hgtest.h"

// ---- firmware ----
#include "Config.h"
#include "SystemState.h"
#include "Telemetry.h"

// ---- PC software (C), in its own namespace ----
#define _Static_assert static_assert
namespace sw {
extern "C" {
#include "application.h"
#include "config.h"
#include "parser.h"
#include "protocol.h"
}
}  // namespace sw
#undef _Static_assert

// ---------------------------------------------------------------------------
static std::vector<std::string> lines(const std::string& text) {
  std::vector<std::string> out;
  std::string cur;
  for (char c : text) {
    if (c == '\n') {
      if (!cur.empty() && cur.back() == '\r') cur.pop_back();
      out.push_back(cur);
      cur.clear();
    } else {
      cur += c;
    }
  }
  return out;
}

static std::string fwLine(Telemetry& tm, const SystemState& s) {
  Serial.takeOutput();
  tm.sendStatus(s);
  std::vector<std::string> l = lines(Serial.takeOutput());
  return l.empty() ? std::string() : l[0];
}

static uint32_t rng = 1;
static uint32_t rnd(uint32_t n) {  // deterministic LCG
  rng = rng * 1103515245u + 12345u;
  return (rng >> 8) % n;
}

static SystemState randomState() {
  SystemState s;
  s.status.uptimeMs = rnd(0x7FFFFFFF) * 2u + rnd(2);
  s.light.valid = rnd(4) != 0;
  for (int i = 0; i < 4; ++i) s.light.raw[i] = static_cast<uint16_t>(rnd(1024));
  s.tracking.errorValid = rnd(3) != 0;
  s.tracking.panError = static_cast<int16_t>(static_cast<int>(rnd(201)) - 100);
  s.tracking.tiltError = static_cast<int16_t>(static_cast<int>(rnd(201)) - 100);
  s.tracking.panCommand.valid = rnd(5) != 0;
  s.tracking.panCommand.angleDeg = static_cast<uint8_t>(10 + rnd(161));
  s.tracking.tiltCommand.valid = rnd(5) != 0;
  s.tracking.tiltCommand.angleDeg = static_cast<uint8_t>(10 + rnd(161));
  s.tracking.actuatorsEnabled = rnd(2) != 0;
  PowerChannel* ch[2] = {&s.power.solar, &s.power.load};
  for (PowerChannel* c : ch) {
    c->valid = rnd(4) != 0;
    c->busVoltage_mV = static_cast<int32_t>(rnd(8192)) * 4;
    c->current_mA = static_cast<int32_t>(rnd(6553)) - 3276;
    c->power_mW = static_cast<int32_t>(rnd(65536)) * 2;
  }
  s.battery.voltageValid = s.power.load.valid;
  s.battery.voltage_mV = s.power.load.busVoltage_mV;
  s.battery.level = static_cast<BatteryLevel>(rnd(5));
  s.energy.criticalLoadCommand = static_cast<OutputCommand>(rnd(2));
  s.energy.secondaryLoadCommand = static_cast<OutputCommand>(rnd(2));
  s.energy.sourceCommand = static_cast<SourceSelect>(rnd(2));
  s.energy.commandsValid = rnd(2) != 0;
  s.status.hardwareAccessEnabled = rnd(2) != 0;
  return s;
}

/// Compares the firmware state with what the PC parsed from its line.
static bool sameValues(const SystemState& s, const sw::TelemetrySample& p) {
  bool ok = true;
  ok = ok && p.device_uptime_ms == s.status.uptimeMs;
  ok = ok && p.ldr_valid == s.light.valid;
  if (s.light.valid)
    for (int i = 0; i < 4; ++i) ok = ok && p.ldr[i] == s.light.raw[i];
  ok = ok && p.horizontal.pid.error_valid == s.tracking.errorValid;
  ok = ok && p.vertical.pid.error_valid == s.tracking.errorValid;
  if (s.tracking.errorValid) {
    ok = ok && p.horizontal.pid.error_pct == static_cast<float>(s.tracking.panError);
    ok = ok && p.vertical.pid.error_pct == static_cast<float>(s.tracking.tiltError);
  }
  ok = ok && p.horizontal.command_valid == s.tracking.panCommand.valid;
  if (s.tracking.panCommand.valid)
    ok = ok && p.horizontal.command_deg == static_cast<float>(s.tracking.panCommand.angleDeg);
  ok = ok && p.vertical.command_valid == s.tracking.tiltCommand.valid;
  if (s.tracking.tiltCommand.valid)
    ok = ok && p.vertical.command_deg == static_cast<float>(s.tracking.tiltCommand.angleDeg);
  ok = ok && p.servos_enabled == s.tracking.actuatorsEnabled;
  const PowerChannel* fc[2] = {&s.power.solar, &s.power.load};
  const sw::PowerMeasurement* pc[2] = {&p.solar, &p.load};
  for (int i = 0; i < 2; ++i) {
    ok = ok && pc[i]->valid == fc[i]->valid;
    if (fc[i]->valid) {
      ok = ok && fabs(pc[i]->voltage_V - fc[i]->busVoltage_mV / 1000.0) < 1e-3;  // mV -> V
      ok = ok && pc[i]->current_mA == static_cast<float>(fc[i]->current_mA);
      ok = ok && pc[i]->power_mW == static_cast<float>(fc[i]->power_mW);
    }
  }
  ok = ok && p.battery_valid == s.battery.voltageValid;
  if (s.battery.voltageValid) ok = ok && fabs(p.battery_V - s.battery.voltage_mV / 1000.0) < 1e-3;
  // Enum mapping firmware -> PC.
  const sw::HgBatteryLevel lv[5] = {sw::HG_BATTERY_UNKNOWN, sw::HG_BATTERY_CRITICAL,
                                    sw::HG_BATTERY_LOW, sw::HG_BATTERY_NORMAL,
                                    sw::HG_BATTERY_FULL};
  ok = ok && p.battery_level == lv[static_cast<int>(s.battery.level)];
  ok = ok && p.critical_load == (s.energy.criticalLoadCommand == OutputCommand::On
                                     ? sw::HG_SWITCH_ON : sw::HG_SWITCH_OFF);
  ok = ok && p.secondary_load == (s.energy.secondaryLoadCommand == OutputCommand::On
                                      ? sw::HG_SWITCH_ON : sw::HG_SWITCH_OFF);
  ok = ok && p.source == (s.energy.sourceCommand == SourceSelect::Switched
                              ? sw::HG_SOURCE_SOLAR : sw::HG_SOURCE_BATTERY);
  ok = ok && p.commands_valid == s.energy.commandsValid;
  ok = ok && p.hw_enabled == s.status.hardwareAccessEnabled;
  return ok;
}

static Telemetry gTm;

// ===========================================================================
static void link01_constants() {
  CHECK_EQ(Config::UART_BAUD_RATE, HG_DEFAULT_BAUD);
  CHECK_EQ(Config::INTERVAL_TELEMETRY_MS, HG_FW_TELEMETRY_INTERVAL_MS);
  CHECK_EQ(Config::TRACK_DEADBAND_PCT, HG_FW_DEADBAND_PCT);
  CHECK_EQ(Config::LDR_COUNT, HG_LDR_COUNT);
}

static void link02_boot_header() {
  Serial.clear();
  Telemetry tm;
  tm.begin(true);
  std::vector<std::string> l = lines(Serial.takeOutput());
  CHECK_EQ(l.size(), 2u);
  if (l.size() < 2) return;
  CHECK(sw::protocol_classify_line(l[0].c_str()) == sw::HG_LINE_COMMENT);
  CHECK(sw::protocol_classify_line(l[1].c_str()) == sw::HG_LINE_HEADER);
  CHECK(sw::protocol_header_matches(l[1].c_str()));
  if (!sw::protocol_header_matches(l[1].c_str())) {
    printf("      FW: %s\n      PC: %s\n", l[1].c_str(), sw::protocol_expected_header());
  }
}

static void link03_default_and_full() {
  SystemState s;  // power-on state: nothing valid
  sw::TelemetrySample p;
  std::string line = fwLine(gTm, s);
  CHECK(sw::parser_parse_telemetry(line.c_str(), &p) == sw::HG_PARSE_OK);
  CHECK(sameValues(s, p));
  CHECK(!p.ldr_valid && !p.solar.valid && !p.battery_valid);
  CHECK(p.battery_level == sw::HG_BATTERY_UNKNOWN);

  s.status.uptimeMs = 4294967295UL;
  s.light.valid = true;
  s.light.raw[0] = 0; s.light.raw[1] = 1023; s.light.raw[2] = 1; s.light.raw[3] = 512;
  s.tracking.errorValid = true; s.tracking.panError = -100; s.tracking.tiltError = 100;
  s.tracking.panCommand.valid = true; s.tracking.panCommand.angleDeg = 10;
  s.tracking.tiltCommand.valid = true; s.tracking.tiltCommand.angleDeg = 170;
  s.power.solar.valid = true; s.power.solar.busVoltage_mV = 32764;
  s.power.solar.current_mA = -3276; s.power.solar.power_mW = 131070;
  s.power.load = s.power.solar;
  s.battery.voltageValid = true; s.battery.voltage_mV = 32764; s.battery.level = BatteryLevel::Full;
  s.energy.commandsValid = true; s.energy.sourceCommand = SourceSelect::Switched;
  s.status.hardwareAccessEnabled = true;
  line = fwLine(gTm, s);
  const sw::HgParseResult r = sw::parser_parse_telemetry(line.c_str(), &p);
  CHECK(r == sw::HG_PARSE_OK);
  if (r != sw::HG_PARSE_OK) printf("      %s -> %s\n", line.c_str(), sw::parser_result_text(r));
  CHECK(sameValues(s, p));
}

static void link04_random_roundtrip() {
  int bad = 0;
  for (int i = 0; i < 20000; ++i) {
    const SystemState s = randomState();
    const std::string line = fwLine(gTm, s);
    sw::TelemetrySample p;
    const sw::HgParseResult r = sw::parser_parse_telemetry(line.c_str(), &p);
    if (r != sw::HG_PARSE_OK || !sameValues(s, p)) {
      if (bad < 3) printf("      mismatch: %s (%s)\n", line.c_str(), sw::parser_result_text(r));
      ++bad;
    }
  }
  CHECK_EQ(bad, 0);
}

static void link05_command_replies() {
  SystemState s;
  s.status.faultFlags = FAULT_SOLAR_SENSOR;
  Serial.clear();
  Serial.feedInput("PING\nFAULTS\nHELP\nXYZ\nSTATUS\n");
  gTm.processIncoming(s);
  std::vector<std::string> l = lines(Serial.takeOutput());
  CHECK_EQ(l.size(), 5u);
  if (l.size() < 5) return;
  CHECK(sw::protocol_classify_line(l[0].c_str()) == sw::HG_LINE_PONG);
  CHECK(sw::protocol_classify_line(l[1].c_str()) == sw::HG_LINE_COMMENT);  // #FAULTS,2
  CHECK(sw::protocol_classify_line(l[2].c_str()) == sw::HG_LINE_COMMENT);
  CHECK(sw::protocol_classify_line(l[3].c_str()) == sw::HG_LINE_DEVICE_ERROR);
  CHECK(sw::protocol_classify_line(l[4].c_str()) == sw::HG_LINE_TELEMETRY_V1);
  // Every command the PC can send is understood by the firmware.
  const sw::HgCommand cmds[] = {sw::HG_CMD_PING, sw::HG_CMD_STATUS, sw::HG_CMD_HEADER,
                                sw::HG_CMD_HELP};
  for (sw::HgCommand c : cmds) {
    char buf[16];
    CHECK(sw::protocol_format_command(c, buf, sizeof(buf)) > 0u);
    Serial.clear();
    Serial.feedInput(buf);
    gTm.processIncoming(s);
    CHECK(Serial.output().find("ERR") == std::string::npos);
    CHECK(!Serial.output().empty());
  }
}

/// Whole PC pipeline fed with the firmware's raw bytes (CRLF, 1 byte at a time).
static void link06_pipeline_bytes() {
  sw::AppOptions opt;
  char err[256];
  sw::app_default_options(&opt);
  opt.simulate = true;  // no COM port; we feed the bytes ourselves
  opt.no_csv = true;
  opt.quiet = true;
  sw::Application* app = static_cast<sw::Application*>(calloc(1, sizeof(sw::Application)));
  CHECK(app != nullptr && sw::app_init(app, &opt, 1000, err, sizeof(err)));
  if (app == nullptr) return;

  Serial.clear();
  Telemetry tm;
  tm.begin(true);  // boot text + header
  SystemState s;
  s.light.valid = true;
  for (int i = 0; i < 4; ++i) s.light.raw[i] = 512;
  s.power.solar.valid = true; s.power.solar.busVoltage_mV = 6000;
  s.power.solar.current_mA = 150; s.power.solar.power_mW = 900;
  s.power.load.valid = true; s.power.load.busVoltage_mV = 3700;
  s.power.load.current_mA = 100; s.power.load.power_mW = 370;
  for (uint32_t t = 1000; t <= 10000; t += 1000) {
    s.status.uptimeMs = t;
    tm.sendStatus(s);
  }
  const std::string bytes = Serial.takeOutput();
  CHECK(bytes.find("\r\n") != std::string::npos);  // Arduino println = CRLF
  for (size_t i = 0; i < bytes.size(); ++i) {
    sw::app_feed_bytes(app, reinterpret_cast<const uint8_t*>(&bytes[i]), 1, 2000 + i);
  }
  const sw::SystemState* st = sw::data_manager_state(&app->data);
  CHECK_EQ(st->comm.lines_telemetry, 10);
  CHECK_EQ(st->comm.lines_rejected, 0);
  CHECK(st->header_seen && st->header_matches);
  CHECK(st->has_sample);
  CHECK((st->latest.status_flags & sw::HG_STATUS_FW_MOCK) != 0);  // hw_enabled=0
  CHECK_NEAR(st->latest.solar.power_mW, 900.0, 1e-6);
  // 9 s of 900 mW = 2.25 mWh solar energy, integrated from device time.
  CHECK_NEAR(app->energy.solar.energy_mWh, 900.0 * 9.0 / 3600.0, 1e-6);
  free(app);
}

/// Every truncated prefix of a valid firmware line must be rejected.
static void link07_truncated_lines() {
  SystemState s = randomState();
  s.light.valid = true; s.tracking.errorValid = true;
  s.power.solar.valid = s.power.load.valid = s.battery.voltageValid = true;
  const std::string line = fwLine(gTm, s);
  int accepted = 0;
  for (size_t n = 0; n < line.size(); ++n) {
    sw::TelemetrySample p;
    if (sw::parser_parse_telemetry(line.substr(0, n).c_str(), &p) == sw::HG_PARSE_OK) {
      ++accepted;
      printf("      accepted truncated line: %s\n", line.substr(0, n).c_str());
    }
  }
  CHECK_EQ(accepted, 0);
}

/// Random single-character corruption: count how many slip through. A
/// corruption can only pass if it turns one valid value into another valid
/// value (e.g. a digit into another digit); the PC cannot detect that
/// without a checksum. This is reported, not hidden.
static void link08_corruption() {
  int accepted = 0, total = 0, digitOnly = 0;
  const char junk[] = "x,9-.N\x01 ";
  for (int i = 0; i < 5000; ++i) {
    SystemState s = randomState();
    std::string line = fwLine(gTm, s);
    const size_t pos = rnd(static_cast<uint32_t>(line.size()));
    const char repl = junk[rnd(sizeof(junk) - 1)];
    if (line[pos] == repl) continue;
    const bool digitToDigit = (repl == '9' && line[pos] >= '0' && line[pos] <= '9');
    line[pos] = repl;
    sw::TelemetrySample p;
    ++total;
    if (sw::parser_parse_telemetry(line.c_str(), &p) == sw::HG_PARSE_OK) {
      ++accepted;
      if (digitToDigit) ++digitOnly;
    }
  }
  printf("      corrupted lines: %d, accepted: %d (of which digit->digit: %d)\n",
         total, accepted, digitOnly);
  // Everything that passes must be an undetectable digit->digit change or a
  // change that still forms a valid value (e.g. '-' in front of a number in
  // a signed field, or 'N' making "NA" valid). We only require that the vast
  // majority is caught.
  CHECK(accepted * 4 < total);
}

int main() {
  printf("HelioGrid FW <-> SW link tests (real firmware Telemetry -> real PC parser)\n\n");
  Serial.clear();
  gTm.begin(true);
  runCase("LINK-01", "firmware Config.h vs PC config.h constants",
          "baud 115200, interval 1000 ms, dead band 3 %, 4 LDRs equal", link01_constants);
  runCase("LINK-02", "firmware boot output", "comment + header; PC header check passes",
          link02_boot_header);
  runCase("LINK-03", "power-on state and extreme full state", "PC parses OK, values identical",
          link03_default_and_full);
  runCase("LINK-04", "20000 random firmware states", "every line parses, every value identical",
          link04_random_roundtrip);
  runCase("LINK-05", "PING/FAULTS/HELP/unknown/STATUS replies; PC commands",
          "classified PONG/comment/ERR/telemetry; every PC command understood",
          link05_command_replies);
  runCase("LINK-06", "firmware bytes (CRLF) fed 1 byte at a time into PC pipeline",
          "10 samples, 0 rejects, header OK, Mock flag, energy 2.25 mWh", link06_pipeline_bytes);
  runCase("LINK-07", "every truncated prefix of a firmware line", "all rejected",
          link07_truncated_lines);
  runCase("LINK-08", "5000 lines with one random character corrupted",
          "most rejected; undetectable ones counted", link08_corruption);
  return finishTests("FW-SW link tests");
}
