/**
 * @file    LightSensors.cpp
 * @brief   LightSensors implementation: LDR acquisition, moving-average
 *          filter (circular buffer) and stuck-sensor detection.
 */
#include "LightSensors.h"

namespace {
// LDR channel -> analog pin. Order follows Config::PIN_LDR_0..3.
// Physical position of each LDR on the head is still [VERIFY].
const uint8_t kLdrPins[Config::LDR_COUNT] = {
    Config::PIN_LDR_0, Config::PIN_LDR_1, Config::PIN_LDR_2, Config::PIN_LDR_3};

// Initial simulated reading: mid-scale of the 10-bit ADC (0..1023),
// i.e. "all four sensors see the same light".
constexpr uint16_t MOCK_DEFAULT_VALUE = 512;
constexpr uint16_t ADC_MAX = 1023;
}  // namespace

LightSensors::LightSensors() {
  for (uint8_t i = 0; i < Config::LDR_COUNT; ++i) {
    mockValues_[i] = MOCK_DEFAULT_VALUE;
  }
  resetFilter();
}

bool LightSensors::begin(ModuleMode requested) {
  status_.mode = Config::resolveMode(requested);
  resetFilter();

  switch (status_.mode) {
    case ModuleMode::Hardware:
      // Analog pins are inputs after reset; no pinMode() is required.
      // ADC reference stays the default AVcc (5 V).  [VERIFY]
      status_.initialized = true;
      break;
    case ModuleMode::Mock:
      status_.initialized = true;
      break;
    case ModuleMode::Disabled:
    default:
      status_.initialized = false;
      break;
  }
  return status_.initialized;
}

void LightSensors::resetFilter() {
  for (uint8_t ch = 0; ch < Config::LDR_COUNT; ++ch) {
    for (uint8_t k = 0; k < Config::LDR_FILTER_WINDOW; ++k) {
      history_[ch][k] = 0;
    }
    sum_[ch]        = 0;
    stuckCount_[ch] = 0;
  }
  head_  = 0;
  count_ = 0;
}

void LightSensors::filterSample(const uint16_t raw[Config::LDR_COUNT],
                                uint16_t filtered[Config::LDR_COUNT]) {
  // Circular buffer: the slot at head_ holds the OLDEST sample once the
  // window is full. Subtract it from the running sum, store the new one.
  for (uint8_t ch = 0; ch < Config::LDR_COUNT; ++ch) {
    if (count_ == Config::LDR_FILTER_WINDOW) {
      sum_[ch] = static_cast<uint16_t>(sum_[ch] - history_[ch][head_]);
    }
    history_[ch][head_] = raw[ch];
    sum_[ch] = static_cast<uint16_t>(sum_[ch] + raw[ch]);
  }
  head_ = static_cast<uint8_t>((head_ + 1) % Config::LDR_FILTER_WINDOW);
  if (count_ < Config::LDR_FILTER_WINDOW) {
    ++count_;
  }
  // Rounded integer average over the samples received so far.
  for (uint8_t ch = 0; ch < Config::LDR_COUNT; ++ch) {
    filtered[ch] = static_cast<uint16_t>((sum_[ch] + count_ / 2) / count_);
  }
}

bool LightSensors::looksStuck(const uint16_t raw[Config::LDR_COUNT],
                              uint8_t ch) {
  if (ch >= Config::LDR_COUNT) {
    return false;
  }
  bool otherLit  = false;  // some other LDR clearly sees light
  bool otherDark = false;  // some other LDR is clearly not saturated
  for (uint8_t i = 0; i < Config::LDR_COUNT; ++i) {
    if (i == ch) continue;
    if (raw[i] >= Config::LDR_FAULT_OTHER_LIT_RAW) otherLit = true;
    if (raw[i] <= ADC_MAX - Config::LDR_FAULT_OTHER_LIT_RAW) otherDark = true;
  }
  if (Config::LDR_FAULT_DETECT_LOW && raw[ch] <= Config::LDR_FAULT_LOW_RAW &&
      otherLit) {
    return true;
  }
  if (Config::LDR_FAULT_DETECT_HIGH && raw[ch] >= Config::LDR_FAULT_HIGH_RAW &&
      otherDark) {
    return true;
  }
  return false;
}

uint8_t LightSensors::updateStuckMask(const uint16_t raw[Config::LDR_COUNT]) {
  // A channel must look stuck for LDR_FAULT_PERSIST_SAMPLES samples in a row
  // before it is reported, so a short shadow does not raise a fault.
  uint8_t mask = 0;
  for (uint8_t ch = 0; ch < Config::LDR_COUNT; ++ch) {
    if (looksStuck(raw, ch)) {
      if (stuckCount_[ch] < Config::LDR_FAULT_PERSIST_SAMPLES) {
        ++stuckCount_[ch];
      }
    } else {
      stuckCount_[ch] = 0;  // one good sample clears it
    }
    if (stuckCount_[ch] >= Config::LDR_FAULT_PERSIST_SAMPLES) {
      mask = static_cast<uint8_t>(mask | (1u << ch));
    }
  }
  return mask;
}

void LightSensors::update(LightState& out, uint32_t nowMs) {
  if (!status_.active()) {
    out.valid     = false;
    out.faultMask = 0;
    return;
  }

  for (uint8_t i = 0; i < Config::LDR_COUNT; ++i) {
    if (status_.mode == ModuleMode::Hardware) {
      out.raw[i] = static_cast<uint16_t>(analogRead(kLdrPins[i]));
    } else {  // Mock
      out.raw[i] = mockValues_[i];
    }
  }

  filterSample(out.raw, out.filtered);
  out.faultMask   = updateStuckMask(out.raw);
  out.timestampMs = nowMs;
  out.valid       = true;
}

void LightSensors::setMockReading(uint8_t channel, uint16_t value) {
  if (channel >= Config::LDR_COUNT) {
    return;  // Ignore out-of-range channel.
  }
  if (value > ADC_MAX) {
    value = ADC_MAX;  // Keep within the 10-bit ADC range.
  }
  mockValues_[channel] = value;
}

const ModuleStatus& LightSensors::status() const { return status_; }
