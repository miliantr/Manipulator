// =============================================================================
// BaseAxisController - closed-loop position control of Joint 5 (NEMA17 base)
// with the AS5600 as the ACTUAL position sensor.
//
//   requested target -> setpoint shaping (maxSpeed) -> shaped target + its
//   velocity (feed-forward) -> error = shaped - AS5600 angle
//   -> v = ff + sign(e)*min(kp*|e|, sqrt(2*a*|e|))  (deadband w/ hysteresis)
//   -> StepperController velocity mode (accel-limited, ISR step generation)
//
// The step counter is NOT trusted as position: it is re-synchronised from the
// AS5600 whenever the loop is enabled and continuously compared with it. A
// growing disagreement means missed steps, a slipping coupling or a bad magnet
// -> FAULT_STEP_MISMATCH.
// =============================================================================
#ifndef BASE_AXIS_CONTROLLER_H
#define BASE_AXIS_CONTROLLER_H

#include <Arduino.h>
#include "Types.h"
#include "StepperController.h"
#include "AS5600Encoder.h"

class BaseAxisController {
public:
  enum Mode : uint8_t { MODE_OFF, MODE_CLOSED_LOOP, MODE_TEST, MODE_AUTOCAL };

  void begin(StepperController* stepper, AS5600Encoder* enc, StepperConfig* cfg);
  void applyConfig();                       // after calibration changes
  float stepsPerDegree() const { return spd_; }

  bool enableClosedLoop();                  // hold current position
  void setTarget(float deg);
  bool startTestMove(int32_t steps, bool limitsKnown); // open-loop diagnostic move
  bool startAutoCal(bool limitsKnown);      // "cal step auto": measure steps/deg + direction
  bool takeAutoCalResult();                 // true once after a successful auto calibration
  void disable();                           // halt + driver disabled
  void update(uint32_t now);

  Mode mode() const { return mode_; }
  bool isActive() const { return mode_ != MODE_OFF; }
  bool atTarget() const;
  float requestedTarget() const { return requested_; }
  float shapedTarget() const { return shaped_; }
  float error() const { return error_; }
  float driftDeg() const { return drift_; }
  FaultCode fault() const { return fault_; }
  void clearFault() { fault_ = FAULT_NONE; }
  float clampToLimits(float deg) const;

private:
  void resyncStepCounter();
  void updateAutoCal();
  void trip(FaultCode code);

  StepperController* stepper_ = nullptr;
  AS5600Encoder* enc_ = nullptr;
  StepperConfig* cfg_ = nullptr;
  Mode mode_ = MODE_OFF;
  FaultCode fault_ = FAULT_NONE;
  float spd_ = 1.0f;          // steps per joint degree
  float requested_ = 0;
  float shaped_ = 0;
  float error_ = 0;
  float ffFilt_ = 0;
  float drift_ = 0;
  float mismatchRef_ = 0;
  bool holding_ = true;
  uint32_t lastCtrlMs_ = 0;
  bool followActive_ = false;
  uint32_t followStartMs_ = 0;
  // test move bookkeeping
  int32_t testSteps_ = 0;
  float testStartEnc_ = 0;
  // auto calibration
  uint8_t autoPhase_ = 0;
  float autoStartEnc_ = 0;
  bool autoLimitsKnown_ = false;
  bool autoOk_ = false;
  float autoSpd_ = 0;
  bool autoInvert_ = false;
};

#endif
