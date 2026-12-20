/**
 * @file    Arduino.h  (PC MOCK, not the real Arduino core)
 * @brief   Minimal stand-in for the Arduino API so the unchanged firmware
 *          .cpp files compile and run on the PC with g++.
 *
 * Every hardware call is replaced by software:
 *   millis()       -> a variable the test sets (mock::setMillis)
 *   analogRead()   -> values the test sets (mock::analog[])
 *   digitalWrite() -> recorded in mock::pinLevel[] / mock::pinIsOutput[]
 *   Serial         -> output collected in a std::string, input queued
 *
 * Only what the HelioGrid firmware uses is provided. TEST CODE ONLY.
 */
#ifndef HG_MOCK_ARDUINO_H
#define HG_MOCK_ARDUINO_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <string>

#include "avr/pgmspace.h"

// ---- digital / analog constants (Arduino Uno numbering) ----
#define HIGH   0x1
#define LOW    0x0
#define INPUT  0x0
#define OUTPUT 0x1

constexpr uint8_t A0 = 14;
constexpr uint8_t A1 = 15;
constexpr uint8_t A2 = 16;
constexpr uint8_t A3 = 17;
constexpr uint8_t A4 = 18;
constexpr uint8_t A5 = 19;

namespace mock {
constexpr int PIN_COUNT = 20;
extern uint32_t nowMs;
extern int      analog[PIN_COUNT];      ///< value analogRead(pin) returns
extern uint8_t  pinLevel[PIN_COUNT];    ///< last digitalWrite level
extern bool     pinIsOutput[PIN_COUNT];
extern uint32_t digitalWrites;          ///< count of digitalWrite calls
extern uint32_t analogReads;
void setMillis(uint32_t ms);
void advanceMillis(uint32_t ms);
void resetPins();
}  // namespace mock

uint32_t millis();
int      analogRead(uint8_t pin);
void     digitalWrite(uint8_t pin, uint8_t level);
void     pinMode(uint8_t pin, uint8_t mode);

// ---- F() strings: on the PC they are ordinary char pointers ----
class __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper*>(s))

// ---- Serial ----
class MockSerial {
 public:
  void begin(unsigned long baud);
  int  available();
  int  read();

  size_t print(const __FlashStringHelper* s);
  size_t print(const char* s);
  size_t print(char c);
  size_t print(unsigned char v);   // Arduino prints uint8_t as a number
  size_t print(int v);
  size_t print(unsigned int v);
  size_t print(long v);
  size_t print(unsigned long v);

  size_t println();
  template <typename T>
  size_t println(T v) {
    const size_t n = print(v);
    return n + println();
  }

  // ---- test side ----
  void        feedInput(const char* text);  ///< bytes the "PC" sends
  std::string takeOutput();                 ///< returns and clears output
  const std::string& output() const { return out_; }
  void        clear();
  unsigned long baud() const { return baud_; }
  bool        begun() const { return begun_; }

 private:
  std::string   out_;
  std::string   in_;
  size_t        inPos_ = 0;
  unsigned long baud_  = 0;
  bool          begun_ = false;
};

extern MockSerial Serial;

#endif  // HG_MOCK_ARDUINO_H
