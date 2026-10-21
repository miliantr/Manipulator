// Servo stub: publishes the pulse width per pin to the simulated plant.
#pragma once
#include "Arduino.h"

extern int g_servoPulse[70];     // us, per pin
extern bool g_servoAttached[70];

class Servo {
public:
  uint8_t attach(int pin) { return attach(pin, 544, 2400); }
  uint8_t attach(int pin, int, int) {
    pin_ = pin;
    g_servoAttached[pin] = true;
    g_servoPulse[pin] = us_;
    return 0;
  }
  void detach() {
    if (pin_ >= 0) g_servoAttached[pin_] = false;
    attached_ = false;
    pin_ = -1;
  }
  bool attached() const { return pin_ >= 0 && g_servoAttached[pin_]; }
  void writeMicroseconds(int us) {
    us = constrain(us, 544, 2400);
    us_ = us;
    if (attached()) g_servoPulse[pin_] = us;
  }
  int readMicroseconds() const { return us_; }

private:
  int pin_ = -1;
  int us_ = 1500;
  bool attached_ = false;
};
