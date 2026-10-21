#include "ServoController.h"

void ServoController::begin(uint8_t index, uint8_t pin, ServoConfig* cfg, const PositionSensor* sensor) {
  index_ = index;
  pin_ = pin;
  cfg_ = cfg;
  sensor_ = sensor;
  mode_ = MODE_OFF;
  pwm_ = cfg_->stopPWM;
  pinMode(pin_, OUTPUT);
  digitalWrite(pin_, LOW); // no pulses -> servo idle
}

float ServoController::clampToLimits(float deg) const {
  if (deg < cfg_->minAngle) return cfg_->minAngle;
  if (deg > cfg_->maxAngle) return cfg_->maxAngle;
  return deg;
}

void ServoController::writePWM(uint16_t us) {
  if (us < SERVO_PWM_ABS_MIN) us = SERVO_PWM_ABS_MIN;
  if (us > SERVO_PWM_ABS_MAX) us = SERVO_PWM_ABS_MAX;
  pwm_ = us;
  servo_.writeMicroseconds(us);
}

void ServoController::attachIfNeeded() {
  if (servo_.attached()) return;
  // Load the calibrated stop pulse BEFORE attaching: Servo::attach() would
  // otherwise start with its default 1500 us, which is not necessarily the
  // neutral point of this particular continuous-rotation servo.
  servo_.writeMicroseconds(cfg_->stopPWM);
  pwm_ = cfg_->stopPWM;
  servo_.attach(pin_);
}

bool ServoController::enableClosedLoop() {
  if (mode_ == MODE_CLOSED_LOOP) return true;
  if (!sensor_->isValid()) return false;
  const float a = sensor_->angle();
  if (a < cfg_->minAngle - LIMIT_VIOLATION_DEG || a > cfg_->maxAngle + LIMIT_VIOLATION_DEG) return false;
  attachIfNeeded();
  writePWM(cfg_->stopPWM);
  requested_ = shaped_ = clampToLimits(a); // hold where we are, no jump
  error_ = 0;
  vRef_ = 0;
  vMeas_ = 0;
  for (uint8_t k = 0; k < 5; ++k) angleHist_[k] = a;
  histIdx_ = 0;
  boost_ = 0;
  boostDir_ = 0;
  learnedBoost_[0] = learnedBoost_[1] = 0;
  lastMovingMs_ = millis();
  driving_ = false;
  stallActive_ = followActive_ = false;
  lastCtrlMs_ = millis();
  mode_ = MODE_CLOSED_LOOP;
  return true;
}

void ServoController::setTarget(float deg) {
  requested_ = clampToLimits(deg);
}

bool ServoController::setRawPWM(uint16_t us) {
  if (!sensor_->isValid()) return false;
  attachIfNeeded();
  rawPwm_ = constrain(us, SERVO_PWM_ABS_MIN, SERVO_PWM_ABS_MAX);
  rawStartMs_ = millis();
  lastCtrlMs_ = rawStartMs_ - SERVO_CONTROL_PERIOD_MS; // apply on next update
  mode_ = MODE_RAW;
  return true;
}

void ServoController::stop() {
  driving_ = false;
  stallActive_ = followActive_ = false;
  if (mode_ == MODE_OFF || mode_ == MODE_RELEASING) return; // idempotent
  if (servo_.attached()) {
    // Command the calibrated neutral first (digital servos may hold the last
    // pulse after signal loss), then stop pulsing after a few frames.
    writePWM(cfg_->stopPWM);
    releaseStartMs_ = millis();
    mode_ = MODE_RELEASING;
  } else {
    mode_ = MODE_OFF;
  }
}

void ServoController::trip(FaultCode code) {
  if (fault_ == FAULT_NONE) fault_ = code;
  stop();
}

bool ServoController::atTarget() const {
  if (mode_ != MODE_CLOSED_LOOP) return false;
  return fabs(requested_ - sensor_->angle()) <= cfg_->deadband * AT_TARGET_FACTOR;
}

bool ServoController::outwardBeyondLimit(int8_t angleDir, float actual) const {
  return (angleDir > 0 && actual >= cfg_->maxAngle) || (angleDir < 0 && actual <= cfg_->minAngle);
}

void ServoController::update(uint32_t now) {
  if (mode_ == MODE_RELEASING) {
    if (now - releaseStartMs_ >= SERVO_RELEASE_MS) {
      servo_.detach();
      digitalWrite(pin_, LOW);
      mode_ = MODE_OFF;
    }
    return;
  }
  if (mode_ == MODE_OFF) return;
  if (now - lastCtrlMs_ < SERVO_CONTROL_PERIOD_MS) return;

  float dt = (now - lastCtrlMs_) * 0.001f;
  if (dt > 0.1f) dt = 0.1f;
  lastCtrlMs_ = now;

  if (!sensor_->isValid()) { trip(FAULT_SENSOR_POT); return; }
  const float actual = sensor_->angle();
  if (actual < cfg_->minAngle - LIMIT_VIOLATION_DEG || actual > cfg_->maxAngle + LIMIT_VIOLATION_DEG) {
    trip(FAULT_LIMIT);
    return;
  }

  if (mode_ == MODE_CLOSED_LOOP) runClosedLoop(now, dt);
  else runRaw(now);
}

// Effort shaping in "offset from stopPWM" space (signed microseconds).
static int16_t slewEffort(int16_t cur, int16_t wanted, uint16_t startEffort) {
  if (wanted == 0) return 0;                                         // stop: immediate
  if (cur != 0 && ((cur > 0) != (wanted > 0))) return 0;             // reversal: stop first
  if (abs(wanted) <= abs(cur)) return wanted;                        // braking: immediate
  if (cur == 0) {                                                    // start: jump to breakaway
    const int16_t start = wanted > 0 ? (int16_t)startEffort : -(int16_t)startEffort;
    return (abs(start) >= abs(wanted)) ? wanted : start;
  }
  return cur + constrain(wanted - cur, -SERVO_PWM_SLEW_US, SERVO_PWM_SLEW_US); // accelerate: ramp
}

void ServoController::runClosedLoop(uint32_t now, float dt) {
  const float actual = sensor_->angle();
  // Joint speed over the last 5 control cycles (100 ms): pot noise ~ +-1 deg/s.
  vMeas_ = (actual - angleHist_[histIdx_]) / (5.0f * dt);
  angleHist_[histIdx_] = actual;
  histIdx_ = (uint8_t)((histIdx_ + 1) % 5);

  // 1) Setpoint shaping: the target handed to the controller never moves faster
  //    than maxSpeed. This limits joint speed and makes "move to start" a smooth
  //    ramp. Its rate of change is the reference velocity for the feed-forward.
  const float prev = shaped_;
  const float maxStep = cfg_->maxSpeed * dt;
  const float diff = requested_ - shaped_;
  if (diff > maxStep) shaped_ += maxStep;
  else if (diff < -maxStep) shaped_ -= maxStep;
  else shaped_ = requested_;
  vRef_ += 0.5f * ((shaped_ - prev) / dt - vRef_);

  // 2) Error and deadband with hysteresis (stop inside deadband, re-engage only
  //    beyond REENGAGE_FACTOR * deadband) -> no limit-cycling around a static
  //    target. While the target moves the axis is always driven.
  const float err = shaped_ - actual;
  const float aerr = fabs(err);
  error_ = err;
  const bool tracking = fabs(vRef_) > SERVO_TRACKING_DEG_S;
  if (tracking) driving_ = true;
  else if (driving_) { if (aerr <= cfg_->deadband) driving_ = false; }
  else if (aerr > cfg_->deadband * SERVO_REENGAGE_FACTOR) driving_ = true;

  // 3) Command in "angle space":
  //      tracking : c = ffGain * vRef + kp * e
  //      holding  : c = kp * (|e| - deadband) * sign(e)
  //    effort = breakaway(direction) + boost + |c|
  //    - breakaway: effortUp / effortDown, measured by "cal servo N" (differs
  //      when the joint carries weight)
  //    - boost: stiction compensation. Grows while the joint does not move in
  //      the commanded direction, decays once it moves -> a joint that needs
  //      more than the stored breakaway still gets moving, no exact calibration
  //      needed.
  //    - coast-in: a heavy joint keeps moving after the drive stops, so the
  //      drive stops once |e| < speed * brakeS.
  int16_t wanted = 0;
  uint16_t startEffort = 0;
  bool saturated = false;
  float c = cfg_->ffGain * vRef_;
  if (tracking) c += cfg_->kp * err;
  else if (aerr > cfg_->deadband) c += (err > 0 ? 1.0f : -1.0f) * cfg_->kp * (aerr - cfg_->deadband);
  if (driving_ && fabs(c) > 0.05f) {
    const int8_t angleDir = c > 0 ? 1 : -1;
    if (angleDir != boostDir_) {                       // new direction: start from what it needed last time
      if (boostDir_ != 0) learnedBoost_[boostDir_ > 0 ? 0 : 1] = 0.8f * boost_;
      boostDir_ = angleDir;
      boost_ = learnedBoost_[angleDir > 0 ? 0 : 1];
    }
    const float vToward = vMeas_ * angleDir;
    // Stuck = not moving the commanded way for SERVO_STUCK_MS while the error is
    // significant. Slow motion at a trajectory's turning point is not "stuck".
    // "Too slow" = slower than half the remaining distance per second (a heavy
    // joint that only creeps also gets more push), or not moving at all.
    const float vWanted = max(SERVO_MOVING_DEG_S, 0.5f * aerr);
    if (vToward < vWanted && aerr > 2.0f * cfg_->deadband) {
      if (now - lastMovingMs_ >= SERVO_STUCK_MS) boost_ += SERVO_BOOST_RATE_US_S * dt;   // push harder
    } else {
      lastMovingMs_ = now;
      if (aerr < cfg_->deadband || vToward > 2.0f * cfg_->maxSpeed)
        boost_ -= SERVO_BOOST_DECAY_US_S * dt;     // on target / far too fast: not needed
    }
    boost_ = constrain(boost_, 0.0f, SERVO_BOOST_MAX_US);
    const bool coast = !tracking && vToward > SERVO_MOVING_DEG_S && aerr < vToward * cfg_->brakeS;
    if (!outwardBeyondLimit(angleDir, actual) && !coast) {
      const uint16_t breakaway = angleDir > 0 ? cfg_->effortUp : cfg_->effortDown;
      float effort = (float)breakaway + boost_ + fabs(c);
      const int8_t pwmDir = cfg_->inverted ? -angleDir : angleDir;
      const float lim = pwmDir > 0 ? (float)((int16_t)cfg_->maxPWM - (int16_t)cfg_->stopPWM)
                                   : (float)((int16_t)cfg_->stopPWM - (int16_t)cfg_->minPWM);
      if (effort >= lim) { effort = lim; saturated = true; }
      if (effort < 0) effort = 0;
      wanted = (int16_t)(pwmDir * (int16_t)(effort + 0.5f));
      startEffort = (uint16_t)min((float)breakaway + boost_, lim);
    }
    if (boost_ >= SERVO_BOOST_MAX_US) saturated = true;
  } else if (boostDir_ != 0) {
    learnedBoost_[boostDir_ > 0 ? 0 : 1] = 0.8f * boost_;  // remember for the next move this way
    boostDir_ = 0;
    boost_ = 0;
  }

  // 4) Acceleration (slew) limit on the effort, then output.
  const int16_t cur = (int16_t)pwm_ - (int16_t)cfg_->stopPWM;
  const int16_t out = slewEffort(cur, wanted, startEffort);
  writePWM((uint16_t)((int16_t)cfg_->stopPWM + out));

  // 5) Watchdogs.
  if (aerr > FOLLOW_ERR_MAX_DEG) {
    if (!followActive_) { followActive_ = true; followStartMs_ = now; }
    else if (now - followStartMs_ > FOLLOW_ERR_TIME_MS) { trip(FAULT_FOLLOWING); return; }
  } else {
    followActive_ = false;
  }

  // Stall: pushing with everything available and still not moving.
  if (out != 0 && saturated && aerr > STALL_ERR_FACTOR * cfg_->deadband) {
    if (!stallActive_) { stallActive_ = true; stallStartMs_ = now; stallPos_ = actual; }
    else if (now - stallStartMs_ >= STALL_WINDOW_MS) {
      if (fabs(actual - stallPos_) < STALL_MIN_MOVE_DEG) { trip(FAULT_STALL); return; }
      stallStartMs_ = now;
      stallPos_ = actual;
    }
  } else {
    stallActive_ = false;
  }
}

void ServoController::runRaw(uint32_t now) {
  if (now - rawStartMs_ > SERVO_RAW_TIMEOUT_MS) {
    Serial.print(F("Servo ")); Serial.print(index_ + 1);
    Serial.println(F(": open-loop timeout, stopped."));
    stop();
    return;
  }
  // Even open-loop commands never drive a joint further past its limit.
  const int16_t d = (int16_t)rawPwm_ - (int16_t)cfg_->stopPWM;
  int8_t angleDir = d > 0 ? 1 : (d < 0 ? -1 : 0);
  if (cfg_->inverted) angleDir = -angleDir;
  if (angleDir != 0 && outwardBeyondLimit(angleDir, sensor_->angle())) writePWM(cfg_->stopPWM);
  else writePWM(rawPwm_);
}
