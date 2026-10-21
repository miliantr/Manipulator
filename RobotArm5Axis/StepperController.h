// =============================================================================
// StepperController - non-blocking A4988 STEP/DIR/ENABLE driver.
//
// Step pulses are produced by a Timer3 interrupt (CTC mode 12, TOP = ICR3,
// clk/64 = 4 us resolution). The main loop only updates the step interval at
// 1 kHz (speed + acceleration profile). Pulse timing is therefore independent
// of loop jitter caused by SD card access, I2C or Serial, and nothing blocks.
//
// Timer choice: the Servo library on the Mega uses Timer5 for servos 1..12 and
// also defines the COMPA vectors of Timers 1, 3 and 4. This driver uses the
// Timer3 *input-capture* vector (TIMER3_CAPT_vect), which the Servo library does
// not define, so there is no vector collision. Side effect: analogWrite() on
// D2, D3, D5 (Timer3 PWM) is unavailable - those pins are unused here.
//
// Modes:
//   MODE_POSITION : trapezoidal move to targetPosition (open-loop diagnostics)
//   MODE_VELOCITY : accelerate to a commanded speed (used by the closed loop)
// Both modes respect hard step limits (minPosition / maxPosition) in the ISR.
// =============================================================================
#ifndef STEPPER_CONTROLLER_H
#define STEPPER_CONTROLLER_H

#include <Arduino.h>
#include "Config.h"

class StepperController {
public:
  enum Mode : uint8_t { MODE_POSITION, MODE_VELOCITY };

  void begin();
  void update();                       // call every loop pass

  void enable();                       // ENABLE = LOW
  void disable();                      // halt + ENABLE = HIGH (motor unpowered)
  bool isEnabled() const { return enabled_; }

  void setMaxSpeed(float sps);
  void setAcceleration(float sps2);
  float maxSpeed() const { return maxSpeed_; }
  float acceleration() const { return accel_; }
  void setLimits(int32_t minPos, int32_t maxPos);
  int32_t minPosition() const { return minPos_; }
  int32_t maxPosition() const { return maxPos_; }
  void setDirectionInverted(bool inv);

  void setCurrentPosition(int32_t pos);
  int32_t currentPosition() const;
  void moveTo(int32_t target);         // switches to MODE_POSITION
  void move(int32_t relative);
  int32_t targetPosition() const { return target_; }
  void setVelocity(float sps);         // switches to MODE_VELOCITY
  float speed() const { return speed_; }
  bool isMoving() const;
  Mode mode() const { return mode_; }

  void stop();                         // decelerate to rest with the configured accel
  void haltNow();                      // stop pulses immediately

private:
  void applyStepRate(float sps, bool stopAtTarget);

  bool enabled_ = false;
  Mode mode_ = MODE_POSITION;
  float maxSpeed_ = 400.0f;
  float accel_ = 800.0f;
  float speed_ = 0.0f;                 // signed, steps/s
  float velocityCmd_ = 0.0f;
  int32_t target_ = 0;
  int32_t minPos_ = -2000000000L;
  int32_t maxPos_ = 2000000000L;
  uint32_t lastUpdateUs_ = 0;
};

#endif
