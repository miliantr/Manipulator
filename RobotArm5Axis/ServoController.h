// =============================================================================
// ServoController - closed-loop position control of ONE continuous-rotation
// servo using its coupled potentiometer as feedback.
//
// A continuous-rotation servo is a SPEED actuator: the pulse width deviation
// from the calibrated stopPWM sets rotation speed and direction. Servo.write()
// is never used as a position command. Position is obtained by closing the loop:
//
//   requested target -> setpoint shaping (max deg/s) -> error = target - actual
//   -> deadband with hysteresis -> velocity feed-forward + P feedback
//   + breakaway effort per direction + adaptive stiction boost (grows while the
//   joint is stuck) - coast-in braking for heavy joints -> saturation to
//   minPWM..maxPWM -> effort slew limit -> writeMicroseconds()
//
// Watchdogs: sensor validity, joint limit guard/violation, stall, following error.
// =============================================================================
#ifndef SERVO_CONTROLLER_H
#define SERVO_CONTROLLER_H

#include <Arduino.h>
#include <Servo.h>
#include "Types.h"
#include "PositionSensor.h"

class ServoController {
public:
  enum Mode : uint8_t { MODE_OFF, MODE_RELEASING, MODE_CLOSED_LOOP, MODE_RAW };

  void begin(uint8_t index, uint8_t pin, ServoConfig* cfg, const PositionSensor* sensor);

  bool enableClosedLoop();        // attach and hold the current position
  void setTarget(float deg);      // requested target, clamped to joint limits
  bool setRawPWM(uint16_t us);    // open-loop pulse (diagnostics / calibration)
  void stop();                    // stopPWM now, detach after SERVO_RELEASE_MS
  void update(uint32_t nowMs);

  Mode mode() const { return mode_; }
  bool isActive() const { return mode_ == MODE_CLOSED_LOOP || mode_ == MODE_RAW; }
  bool isClosedLoop() const { return mode_ == MODE_CLOSED_LOOP; }
  bool atTarget() const;
  float requestedTarget() const { return requested_; }
  float shapedTarget() const { return shaped_; }
  float error() const { return error_; }
  uint16_t pwm() const { return pwm_; }
  FaultCode fault() const { return fault_; }
  void clearFault() { fault_ = FAULT_NONE; }
  float clampToLimits(float deg) const;

private:
  void attachIfNeeded();
  void writePWM(uint16_t us);
  void runClosedLoop(uint32_t now, float dt);
  void runRaw(uint32_t now);
  void trip(FaultCode code);
  bool outwardBeyondLimit(int8_t angleDir, float actual) const;

  Servo servo_;
  ServoConfig* cfg_ = nullptr;
  const PositionSensor* sensor_ = nullptr;
  uint8_t index_ = 0;
  uint8_t pin_ = 0;
  Mode mode_ = MODE_OFF;
  FaultCode fault_ = FAULT_NONE;

  uint16_t pwm_ = 1500;
  uint16_t rawPwm_ = 1500;
  float requested_ = 0;
  float shaped_ = 0;
  float error_ = 0;
  float vRef_ = 0;          // filtered velocity of the shaped target (deg/s)
  float vMeas_ = 0;         // filtered measured joint speed (deg/s)
  float angleHist_[5] = {0, 0, 0, 0, 0};   // last 5 control-cycle angles (speed over 100 ms)
  uint8_t histIdx_ = 0;
  float boost_ = 0;         // stiction compensation (us), grows while stuck
  int8_t boostDir_ = 0;
  float learnedBoost_[2] = {0, 0};  // boost the last move needed: [0] = +angle, [1] = -angle
  uint32_t lastMovingMs_ = 0;
  bool driving_ = false;

  uint32_t lastCtrlMs_ = 0;
  uint32_t releaseStartMs_ = 0;
  uint32_t rawStartMs_ = 0;

  bool stallActive_ = false;
  uint32_t stallStartMs_ = 0;
  float stallPos_ = 0;
  bool followActive_ = false;
  uint32_t followStartMs_ = 0;
};

#endif
