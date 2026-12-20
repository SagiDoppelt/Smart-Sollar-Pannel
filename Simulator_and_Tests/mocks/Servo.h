/**
 * @file    Servo.h  (PC MOCK)
 * @brief   Records what the firmware asks of each servo instead of
 *          generating PWM. TEST CODE ONLY.
 */
#ifndef HG_MOCK_SERVO_H
#define HG_MOCK_SERVO_H

#include <stdint.h>

class Servo {
 public:
  uint8_t attach(int pin, int minUs, int maxUs) {
    pin_ = pin; minUs_ = minUs; maxUs_ = maxUs; attached_ = true; ++attaches_;
    return 1;
  }
  void write(int angle) { lastAngle_ = angle; ++writes_; }
  void detach() { attached_ = false; }
  bool attached() const { return attached_; }

  // ---- test side ----
  int  lastAngle() const { return lastAngle_; }
  int  writes() const { return writes_; }
  int  pin() const { return pin_; }
  int  minUs() const { return minUs_; }
  int  maxUs() const { return maxUs_; }

 private:
  int  pin_ = -1, minUs_ = 0, maxUs_ = 0;
  int  lastAngle_ = -1;
  int  writes_ = 0, attaches_ = 0;
  bool attached_ = false;
};

#endif  // HG_MOCK_SERVO_H
