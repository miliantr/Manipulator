// =============================================================================
// ServoCalibrator - "cal servo N": finds what the closed loop needs to know
// about one continuous-rotation servo, the way one would test it by hand with
// myservo.write(90) / write(100) / write(80) while watching the joint:
//
//  1. NEUTRAL : hold the stored stop pulse (default write(90) = 1472 us). If the
//               joint creeps, step the pulse until the creep reverses, then
//               bisect until it is still.
//  2. RAMP +  : raise the pulse slowly (4 us every 120 ms) until the joint has
//               moved 2 deg -> breakaway effort and direction above neutral.
//               Brake (short counter-pulse), REST until really still.
//  3. RAMP -  : the same below neutral. A joint that carries weight needs much
//               more effort to lift than to lower: both values are stored.
//  4. GAIN    : drive breakaway + 40 us both ways for 0.3 s (towards the middle
//               of the range first) -> speed -> velocity feed-forward gain.
// Motion is judged by displacement (2 deg), not by noisy speed estimates.
// Every step is printed. Aborts near the joint limits or on an invalid sensor.
// =============================================================================
#ifndef SERVO_CALIBRATOR_H
#define SERVO_CALIBRATOR_H

#include <Arduino.h>
#include "Types.h"
#include "ServoController.h"
#include "PositionSensor.h"

class ServoCalibrator {
public:
  bool start(uint8_t index, ServoController* servo, const PositionSensor* sensor, ServoConfig* cfg);
  bool update(uint32_t now);     // true while running
  void abort();
  bool isRunning() const { return phase_ != PH_IDLE && phase_ != PH_DONE && phase_ != PH_FAILED; }
  bool succeeded() const { return phase_ == PH_DONE; }
  uint8_t index() const { return index_; }

private:
  enum Phase : uint8_t { PH_IDLE, PH_NEUTRAL, PH_REST, PH_RAMP, PH_BRAKE, PH_GAIN, PH_DONE, PH_FAILED };
  enum Next : uint8_t { NEXT_RAMP_DOWN, NEXT_EVALUATE, NEXT_GAIN2, NEXT_FINISH };

  void setPulse(int16_t pwm);
  void beginNeutralTest(int16_t pwm, uint32_t now);
  void onNeutralResult(float rate, bool still, uint32_t now);
  void beginRamp(int8_t dir, uint32_t now);
  void enterRest(Next next, uint32_t now);
  void afterRest(uint32_t now);
  void evaluateRamps(uint32_t now);
  void beginGain(int8_t pwmDir, uint32_t now);
  void finish();
  void fail(const __FlashStringHelper* why);
  void failNoMotion();
  void failOneSided(bool movesAbove);

  ServoController* servo_ = nullptr;
  const PositionSensor* sensor_ = nullptr;
  ServoConfig* cfg_ = nullptr;
  uint8_t index_ = 0;
  Phase phase_ = PH_IDLE;
  Next next_ = NEXT_RAMP_DOWN;

  int16_t pulse_ = 1472;
  int16_t origin_ = 1472;
  int16_t neutral_ = 1472;
  uint32_t t0_ = 0;            // start of the current step
  float aStart_ = 0;           // angle at the start of the current step
  bool measuring_ = false;
  uint32_t tMeasure_ = 0;
  float a0_ = 0;

  // speed estimate (deg/s), updated every 20 ms
  float vEst_ = 0;
  float lastA_ = 0;
  uint32_t lastVMs_ = 0;

  // neutral search
  bool hasPrev_ = false, flipped_ = false, bracket_ = false;
  int16_t prevP_ = 0, bLo_ = 0, bHi_ = 0;
  float prevR_ = 0;
  int8_t dir_ = 1, sLo_ = 0;
  uint8_t nTests_ = 0;
  float rate0_ = 0;

  // ramps: index 0 = pulse above neutral, 1 = below
  int8_t rampDir_ = 1;
  int16_t k_ = 0;
  int16_t kStart_ = 0;        // pulse offset when the joint first moved SCAL_START_DEG
  float sumA_ = 0, refA_ = 0; // mean angle per ramp step
  uint16_t nA_ = 0;
  bool refSet_ = false;
  uint32_t lastStepMs_ = 0;
  bool found_[2] = {false, false};
  uint16_t effPwm_[2] = {0, 0};
  int8_t moveDir_[2] = {0, 0};
  uint32_t stillSinceMs_ = 0;
  bool stillTiming_ = false;
  float restA0_ = 0;

  // speed tests
  int8_t gainFirst_ = 1;
  float gainSpeed_[2] = {0, 0};   // index 0 = above, 1 = below
};

#endif
