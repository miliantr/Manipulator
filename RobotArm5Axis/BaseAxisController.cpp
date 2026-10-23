#include "BaseAxisController.h"

static int32_t roundToLong(float v) { return (int32_t)(v >= 0 ? v + 0.5f : v - 0.5f); }

void BaseAxisController::begin(StepperController* stepper, AS5600Encoder* enc, StepperConfig* cfg) {
  stepper_ = stepper;
  enc_ = enc;
  cfg_ = cfg;
  mode_ = MODE_OFF;
  applyConfig();
}

void BaseAxisController::applyConfig() {
  spd_ = cfg_->stepsPerDegMeasured > 0.0f
             ? cfg_->stepsPerDegMeasured                                   // measured by "cal step auto"
             : (float)cfg_->stepsPerRev * (float)cfg_->microstepping * cfg_->gearRatio / 360.0f;
  if (spd_ < 0.01f) spd_ = 0.01f;
  stepper_->setDirectionInverted(cfg_->invertDir != 0);
  stepper_->setMaxSpeed(cfg_->maxSpeed * spd_);
  stepper_->setAcceleration(cfg_->accel * spd_);
}

float BaseAxisController::clampToLimits(float deg) const {
  if (deg < cfg_->minAngle) return cfg_->minAngle;
  if (deg > cfg_->maxAngle) return cfg_->maxAngle;
  return deg;
}

void BaseAxisController::resyncStepCounter() {
  const float a = enc_->getFilteredAngle();
  stepper_->setCurrentPosition(roundToLong(a * spd_));
  mismatchRef_ = stepper_->currentPosition() / spd_ - a;
  drift_ = 0;
}

bool BaseAxisController::enableClosedLoop() {
  if (mode_ == MODE_CLOSED_LOOP) return true;
  if (!enc_->isValid()) return false;
  const float a = enc_->getFilteredAngle();
  if (a < cfg_->minAngle - LIMIT_VIOLATION_DEG || a > cfg_->maxAngle + LIMIT_VIOLATION_DEG) return false;
  applyConfig();
  resyncStepCounter();
  stepper_->setLimits(roundToLong((cfg_->minAngle - STEPPER_LIMIT_MARGIN_DEG) * spd_),
                      roundToLong((cfg_->maxAngle + STEPPER_LIMIT_MARGIN_DEG) * spd_));
  stepper_->setVelocity(0);
  stepper_->enable();
  requested_ = shaped_ = clampToLimits(a);
  error_ = 0;
  ffFilt_ = 0;
  holding_ = true;
  followActive_ = false;
  lastCtrlMs_ = millis();
  mode_ = MODE_CLOSED_LOOP;
  return true;
}

void BaseAxisController::setTarget(float deg) {
  requested_ = clampToLimits(deg);
}

bool BaseAxisController::startTestMove(int32_t steps, bool limitsKnown) {
  if (mode_ != MODE_OFF) return false;
  applyConfig();
  if (enc_->isValid()) resyncStepCounter();
  else stepper_->setCurrentPosition(0);
  const int32_t pos = stepper_->currentPosition();
  if (limitsKnown) {
    stepper_->setLimits(roundToLong(cfg_->minAngle * spd_), roundToLong(cfg_->maxAngle * spd_));
  } else {
    // Unknown limits: allow exactly the requested (already size-capped) move.
    stepper_->setLimits(min(pos, pos + steps), max(pos, pos + steps));
  }
  testSteps_ = steps;
  testStartEnc_ = enc_->getFilteredAngle();
  stepper_->enable();
  stepper_->move(steps);
  lastCtrlMs_ = millis();
  mode_ = MODE_TEST;
  return true;
}

// "cal step auto": move until the AS5600 has seen BCAL_TRAVEL_DEG, compute
// steps per degree and the step direction, move back, store the result.
// No need to know the microstepping jumpers or the gear ratio.
bool BaseAxisController::startAutoCal(bool limitsKnown) {
  if (mode_ != MODE_OFF || !enc_->isValid()) return false;
  const float a = enc_->getFilteredAngle();
  int32_t target = BCAL_MAX_STEPS;
  if (limitsKnown) {
    const float roomUp = cfg_->maxAngle - a, roomDown = a - cfg_->minAngle;
    if (max(roomUp, roomDown) < BCAL_ROOM_DEG) return false;
    if (roomUp < BCAL_ROOM_DEG) target = -BCAL_MAX_STEPS;   // head for the side with room
  }
  applyConfig();
  stepper_->setCurrentPosition(0);
  stepper_->setLimits(-BCAL_MAX_STEPS, BCAL_MAX_STEPS);
  stepper_->setMaxSpeed(BCAL_SPEED_SPS);
  stepper_->setAcceleration(BCAL_ACCEL_SPS2);
  stepper_->enable();
  stepper_->moveTo(target);
  autoStartEnc_ = a;
  autoLimitsKnown_ = limitsKnown;
  autoPhase_ = 1;
  autoOk_ = false;
  lastCtrlMs_ = millis();
  mode_ = MODE_AUTOCAL;
  Serial.print(F("Base: measuring steps per degree - moving until the AS5600 sees "));
  Serial.print(BCAL_TRAVEL_DEG, 0); Serial.println(F(" deg ..."));
  return true;
}

bool BaseAxisController::takeAutoCalResult() {
  const bool ok = autoOk_;
  autoOk_ = false;
  return ok;
}

void BaseAxisController::updateAutoCal() {
  if (!enc_->isValid()) {
    Serial.println(F("Base calibration FAILED - AS5600 became invalid."));
    disable();
    return;
  }
  const float a = enc_->getFilteredAngle();
  const float moved = a - autoStartEnc_;
  if (autoPhase_ == 1) {
    if (fabs(moved) >= BCAL_TRAVEL_DEG) {
      const int32_t steps = stepper_->currentPosition();
      stepper_->haltNow();
      autoSpd_ = fabs((float)steps / moved);
      autoInvert_ = (steps > 0) != (moved > 0);
      Serial.print(F("  ")); Serial.print((long)steps); Serial.print(F(" steps moved the base "));
      Serial.print(moved, 2); Serial.println(F(" deg - returning ..."));
      autoPhase_ = 2;
      stepper_->moveTo(0);
    } else if (autoLimitsKnown_ && (a < cfg_->minAngle + 3.0f || a > cfg_->maxAngle - 3.0f)) {
      stepper_->haltNow();
      Serial.println(F("Base calibration FAILED - the base approached a limit. Turn it towards the middle and retry."));
      disable();
    } else if (!stepper_->isMoving()) {
      Serial.print(F("Base calibration FAILED - ")); Serial.print(BCAL_MAX_STEPS);
      Serial.print(F(" steps but the AS5600 saw only ")); Serial.print(moved, 2);
      Serial.println(F(" deg: motor not turning (TB6600 supply, current DIP switches, ENA/PUL/DIR wiring) or magnet not on this axis."));
      disable();
    }
    return;
  }
  if (stepper_->isMoving()) return;                 // phase 2: back at the start position
  cfg_->stepsPerDegMeasured = autoSpd_;
  if (autoInvert_) cfg_->invertDir = cfg_->invertDir ? 0 : 1;
  autoOk_ = true;
  disable();
  applyConfig();
  const float nominal = (float)cfg_->stepsPerRev * (float)cfg_->microstepping / 360.0f;
  Serial.print(F("Base: ")); Serial.print(autoSpd_, 3); Serial.print(F(" steps/deg"));
  if (nominal > 0.0f) {
    Serial.print(F(" (= ")); Serial.print(cfg_->stepsPerRev); Serial.print(F(" spr x 1/"));
    Serial.print(cfg_->microstepping); Serial.print(F(" x gear ")); Serial.print(autoSpd_ / nominal, 2);
    Serial.print(F(")"));
  }
  Serial.print(F(", step direction ")); Serial.println(autoInvert_ ? F("reversed") : F("unchanged"));
  Serial.println(F("Use 'cal save' to store in EEPROM."));
}

void BaseAxisController::disable() {
  stepper_->disable();
  mode_ = MODE_OFF;
  holding_ = true;
  followActive_ = false;
}

void BaseAxisController::trip(FaultCode code) {
  if (fault_ == FAULT_NONE) fault_ = code;
  disable();
}

bool BaseAxisController::atTarget() const {
  if (mode_ != MODE_CLOSED_LOOP) return false;
  return fabs(requested_ - enc_->getFilteredAngle()) <= cfg_->deadband * AT_TARGET_FACTOR;
}

void BaseAxisController::update(uint32_t now) {
  if (mode_ == MODE_OFF) return;
  if (now - lastCtrlMs_ < BASE_CONTROL_PERIOD_MS) return;
  float dt = (now - lastCtrlMs_) * 0.001f;
  if (dt > 0.1f) dt = 0.1f;
  lastCtrlMs_ = now;

  if (mode_ == MODE_AUTOCAL) { updateAutoCal(); return; }
  if (mode_ == MODE_TEST) {
    if (stepper_->isMoving()) return;
    const float cmdDeg = testSteps_ / spd_;
    Serial.print(F("Stepper test done: ")); Serial.print(testSteps_);
    Serial.print(F(" steps = ")); Serial.print(cmdDeg, 2); Serial.print(F(" deg commanded"));
    if (enc_->isValid()) {
      Serial.print(F(", AS5600 measured ")); Serial.print(enc_->getFilteredAngle() - testStartEnc_, 2);
      Serial.print(F(" deg"));
    }
    Serial.println();
    disable();
    return;
  }

  if (!enc_->isValid()) { trip(FAULT_SENSOR_ENCODER); return; }
  const float actual = enc_->getFilteredAngle();
  if (actual < cfg_->minAngle - LIMIT_VIOLATION_DEG || actual > cfg_->maxAngle + LIMIT_VIOLATION_DEG) {
    trip(FAULT_LIMIT);
    return;
  }

  // Step counter vs encoder cross-check.
  drift_ = (stepper_->currentPosition() / spd_ - actual) - mismatchRef_;
  if (fabs(drift_) > STEP_MISMATCH_DEG) { trip(FAULT_STEP_MISMATCH); return; }

  // Setpoint shaping + feed-forward velocity of the shaped target.
  const float prev = shaped_;
  const float maxStep = cfg_->maxSpeed * dt;
  const float diff = requested_ - shaped_;
  if (diff > maxStep) shaped_ += maxStep;
  else if (diff < -maxStep) shaped_ -= maxStep;
  else shaped_ = requested_;
  const float ff = (shaped_ - prev) / dt;
  ffFilt_ += 0.5f * (ff - ffFilt_);

  const float err = shaped_ - actual;
  const float aerr = fabs(err);
  error_ = err;

  // Deadband with hysteresis (only while the target is static).
  const bool moving = fabs(ffFilt_) > BASE_FF_HOLD_DEG_S;
  if (holding_) { if (aerr > cfg_->deadband * SERVO_REENGAGE_FACTOR || moving) holding_ = false; }
  else if (aerr <= cfg_->deadband && !moving) holding_ = true;

  float vCmd = 0; // deg/s
  if (!holding_) {
    float fb = cfg_->kp * aerr;
    const float brake = sqrtf(2.0f * cfg_->accel * aerr); // can still stop within |e|
    if (fb > brake) fb = brake;
    vCmd = ffFilt_ + (err > 0 ? fb : -fb);
    if (vCmd > cfg_->maxSpeed) vCmd = cfg_->maxSpeed;
    if (vCmd < -cfg_->maxSpeed) vCmd = -cfg_->maxSpeed;
    if ((vCmd > 0 && actual >= cfg_->maxAngle) || (vCmd < 0 && actual <= cfg_->minAngle)) vCmd = 0;
  }
  stepper_->setVelocity(vCmd * spd_);

  if (aerr > FOLLOW_ERR_MAX_DEG) {
    if (!followActive_) { followActive_ = true; followStartMs_ = now; }
    else if (now - followStartMs_ > FOLLOW_ERR_TIME_MS) { trip(FAULT_FOLLOWING); return; }
  } else {
    followActive_ = false;
  }
}
