/**
 * @file    mock_arduino.cpp  (PC MOCK)
 * @brief   Implementation of the Arduino / Wire mocks. TEST CODE ONLY.
 */
#include "Arduino.h"
#include "Wire.h"

// ===========================================================================
// Time and pins
// ===========================================================================
namespace mock {
uint32_t nowMs = 0;
int      analog[PIN_COUNT]      = {};
uint8_t  pinLevel[PIN_COUNT]    = {};
bool     pinIsOutput[PIN_COUNT] = {};
uint32_t digitalWrites = 0;
uint32_t analogReads   = 0;

void setMillis(uint32_t ms) { nowMs = ms; }
void advanceMillis(uint32_t ms) { nowMs += ms; }  // wraps like the real one
void resetPins() {
  for (int i = 0; i < PIN_COUNT; ++i) {
    analog[i] = 0; pinLevel[i] = LOW; pinIsOutput[i] = false;
  }
  digitalWrites = 0;
  analogReads   = 0;
}
}  // namespace mock

uint32_t millis() { return mock::nowMs; }

int analogRead(uint8_t pin) {
  ++mock::analogReads;
  if (pin >= mock::PIN_COUNT) return 0;
  int v = mock::analog[pin];
  if (v < 0) v = 0;
  if (v > 1023) v = 1023;  // the real ADC cannot return more
  return v;
}

void digitalWrite(uint8_t pin, uint8_t level) {
  ++mock::digitalWrites;
  if (pin < mock::PIN_COUNT) mock::pinLevel[pin] = level ? HIGH : LOW;
}

void pinMode(uint8_t pin, uint8_t mode) {
  if (pin < mock::PIN_COUNT) mock::pinIsOutput[pin] = (mode == OUTPUT);
}

// ===========================================================================
// Serial
// ===========================================================================
MockSerial Serial;

void MockSerial::begin(unsigned long baud) { baud_ = baud; begun_ = true; }

int MockSerial::available() { return static_cast<int>(in_.size() - inPos_); }

int MockSerial::read() {
  if (inPos_ >= in_.size()) return -1;
  return static_cast<unsigned char>(in_[inPos_++]);
}

size_t MockSerial::print(const __FlashStringHelper* s) {
  return print(reinterpret_cast<const char*>(s));
}
size_t MockSerial::print(const char* s) { out_ += s; return strlen(s); }
size_t MockSerial::print(char c) { out_ += c; return 1; }

static size_t appendNumber(std::string& out, const char* fmt, long long v) {
  char buf[32];
  const int n = snprintf(buf, sizeof(buf), fmt, v);
  out += buf;
  return static_cast<size_t>(n);
}
size_t MockSerial::print(unsigned char v) { return appendNumber(out_, "%lld", v); }
size_t MockSerial::print(int v) { return appendNumber(out_, "%lld", v); }
size_t MockSerial::print(unsigned int v) { return appendNumber(out_, "%lld", v); }
size_t MockSerial::print(long v) { return appendNumber(out_, "%lld", v); }
size_t MockSerial::print(unsigned long v) {
  return appendNumber(out_, "%lld", static_cast<long long>(v));
}
size_t MockSerial::println() { out_ += "\r\n"; return 2; }  // like Arduino

void MockSerial::feedInput(const char* text) { in_ += text; }
std::string MockSerial::takeOutput() { std::string s; s.swap(out_); return s; }
void MockSerial::clear() { out_.clear(); in_.clear(); inPos_ = 0; }

// ===========================================================================
// I2C bus with fake devices
// ===========================================================================
namespace mock {
Ina219   ina[2];
bool     oledPresent     = false;
uint32_t oledBytes       = 0;
uint32_t i2cTransactions = 0;

void wireReset() {
  for (int i = 0; i < 2; ++i) ina[i] = Ina219();
  oledPresent = false;
  oledBytes = 0;
  i2cTransactions = 0;
}

void ina219SetRaw(int idx, uint16_t busReg, int16_t currentReg, uint16_t powerReg) {
  ina[idx].reg[2] = busReg;
  ina[idx].reg[4] = static_cast<uint16_t>(currentReg);
  ina[idx].reg[3] = powerReg;
}

void ina219SetPhysical(int idx, int32_t mV, int32_t mA) {
  // Bus voltage register: value in bits 15..3, 4 mV per bit, CNVR bit 1 set.
  const uint16_t bus = static_cast<uint16_t>(((mV / 4) << 3) | 0x0002);
  const int16_t  cur = static_cast<int16_t>(mA * 10);            // 0.1 mA/bit
  long p = static_cast<long>(mV) * mA / 1000;                     // mW
  if (p < 0) p = -p;
  const uint16_t pwr = static_cast<uint16_t>(p / 2);              // 2 mW/bit
  ina219SetRaw(idx, bus, cur, pwr);
}
}  // namespace mock

TwoWire Wire;

static mock::Ina219* inaFor(uint8_t address) {
  if (address == 0x40) return &mock::ina[0];
  if (address == 0x41) return &mock::ina[1];
  return nullptr;
}

void TwoWire::begin() {}
void TwoWire::setClock(uint32_t) {}
void TwoWire::setWireTimeout(uint32_t, bool) {}

void TwoWire::beginTransmission(uint8_t address) { address_ = address; txLen_ = 0; }

size_t TwoWire::write(uint8_t b) {
  // The real Wire library has a 32-byte buffer and drops the rest.
  if (txLen_ >= 32) return 0;
  tx_[txLen_++] = b;
  return 1;
}

uint8_t TwoWire::endTransmission() {
  ++mock::i2cTransactions;
  mock::Ina219* d = inaFor(address_);
  if (d != nullptr) {
    if (!d->present) return 2;  // NACK on address
    if (txLen_ >= 1) d->pointer = tx_[0];
    if (txLen_ >= 3 && tx_[0] < 6) {
      d->reg[tx_[0]] = static_cast<uint16_t>((tx_[1] << 8) | tx_[2]);
      ++d->writes;
    }
    return 0;
  }
  if (address_ == 0x3C) {
    if (!mock::oledPresent) return 2;
    mock::oledBytes += txLen_;
    return 0;
  }
  return 2;  // nobody at this address
}

uint8_t TwoWire::requestFrom(uint8_t address, uint8_t count) {
  ++mock::i2cTransactions;
  rxLen_ = rxPos_ = 0;
  mock::Ina219* d = inaFor(address);
  if (d == nullptr || !d->present || count != 2 || d->pointer >= 6) return 0;
  const uint16_t v = d->reg[d->pointer];
  rx_[0] = static_cast<uint8_t>(v >> 8);
  rx_[1] = static_cast<uint8_t>(v & 0xFF);
  rxLen_ = 2;
  return 2;
}

int TwoWire::read() { return (rxPos_ < rxLen_) ? rx_[rxPos_++] : -1; }
int TwoWire::available() { return rxLen_ - rxPos_; }
