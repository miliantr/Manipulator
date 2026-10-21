#include "ServoCalibrator.h"

static float usToWrite(int16_t us) { return ((float)us - 544.0f) * 180.0f / (2400.0f - 544.0f); }

bool ServoCalibrator::start(uint8_t index, ServoController* servo, const PositionSensor* sensor, ServoConfig* cfg) {
  if (isRunning()) return false;
  if (!sensor->isValid()) return false;
  const float a = sensor->angle();
  if (a < cfg->minAngle + SCAL_GUARD_DEG || a > cfg->maxAngle - SCAL_GUARD_DEG) return false;
  index_ = index;
  servo_ = servo;
  sensor_ = sensor;
  cfg_ = cfg;
  origin_ = neutral_ = (int16_t)cfg->stopPWM;
  hasPrev_ = flipped_ = bracket_ = false;
  dir_ = 1;
  nTests_ = 0;
  found_[0] = found_[1] = false;
  vEst_ = 0;
  lastA_ = a;
  lastVMs_ = millis();
  Serial.print(F("Servo ")); Serial.print(index_ + 1);
  Serial.print(F(": calibration started at ")); Serial.print(a, 1);
  Serial.print(F(" deg (stays within ")); Serial.print(cfg->minAngle + SCAL_GUARD_DEG, 1);
  Serial.print(F("..")); Serial.print(cfg->maxAngle - SCAL_GUARD_DEG, 1);
  Serial.println(F(" deg). Press # to abort."));
  phase_ = PH_NEUTRAL;
  beginNeutralTest(origin_, millis());
  return true;
}

void ServoCalibrator::setPulse(int16_t pwm) {
  pulse_ = constrain(pwm, (int16_t)SERVO_PWM_ABS_MIN, (int16_t)SERVO_PWM_ABS_MAX);
  servo_->setRawPWM((uint16_t)pulse_);
}

void ServoCalibrator::abort() {
  if (!isRunning()) return;
  servo_->stop();
  phase_ = PH_FAILED;
  Serial.print(F("Servo ")); Serial.print(index_ + 1); Serial.println(F(": calibration aborted."));
}

void ServoCalibrator::fail(const __FlashStringHelper* why) {
  servo_->stop();
  phase_ = PH_FAILED;
  Serial.print(F("Servo ")); Serial.print(index_ + 1);
  Serial.print(F(": calibration FAILED - ")); Serial.println(why);
}

void ServoCalibrator::failNoMotion() {
  servo_->stop();
  phase_ = PH_FAILED;
  Serial.print(F("Servo ")); Serial.print(index_ + 1);
  Serial.print(F(": calibration FAILED - no motion on POT")); Serial.print(index_ + 1);
  Serial.print(F(" with pulses from ")); Serial.print(neutral_ - (int16_t)SCAL_RAMP_MAX_US);
  Serial.print(F(" to ")); Serial.print(neutral_ + (int16_t)SCAL_RAMP_MAX_US); Serial.println(F(" us."));
  Serial.println(F("  - servo not turning: servo supply, common GND, signal wire on its pin"));
  Serial.println(F("  - pot not coupled to this joint, joint blocked, or not a continuous-rotation servo"));
}

void ServoCalibrator::failOneSided(bool movesAbove) {
  servo_->stop();
  phase_ = PH_FAILED;
  Serial.print(F("Servo ")); Serial.print(index_ + 1);
  Serial.print(F(": calibration FAILED - the joint moves only with pulses "));
  Serial.print(movesAbove ? F("above ") : F("below ")); Serial.print(neutral_);
  Serial.print(F(" us, not even ")); Serial.print(SCAL_RAMP_MAX_US);
  Serial.println(movesAbove ? F(" us below.") : F(" us above."));
  Serial.println(F("  That direction is blocked or too heavily loaded (arm weight), or the servo is too weak."));
}

// ---------------------------------------------------------------------------
// 1. Neutral: creep test at a pulse, bracket + bisect until still
// ---------------------------------------------------------------------------
void ServoCalibrator::beginNeutralTest(int16_t pwm, uint32_t now) {
  setPulse(pwm);
  t0_ = now;
  aStart_ = sensor_->angle();
  measuring_ = false;
}

void ServoCalibrator::onNeutralResult(float rate, bool still, uint32_t now) {
  if (still) {
    neutral_ = pulse_;
    Serial.print(F("  still pulse found: ")); Serial.print(neutral_); Serial.print(F(" us (write "));
    Serial.print(usToWrite(neutral_), 1); Serial.println(F(")"));
    beginRamp(+1, now);
    return;
  }
  const int8_t s = rate > 0 ? 1 : -1;
  int16_t nextP;
  if (bracket_) {
    if (s == sLo_) bLo_ = pulse_; else bHi_ = pulse_;
    if (abs(bHi_ - bLo_) <= 2) {                  // as close as it gets: accept
      neutral_ = (bLo_ + bHi_) / 2;
      setPulse(neutral_);
      Serial.print(F("  still pulse (bisected): ")); Serial.print(neutral_); Serial.println(F(" us"));
      beginRamp(+1, now);
      return;
    }
    nextP = (bLo_ + bHi_) / 2;
  } else if (hasPrev_ && s != (prevR_ > 0 ? 1 : -1)) {   // creep reversed: neutral in between
    bracket_ = true;
    bLo_ = prevP_; sLo_ = prevR_ > 0 ? 1 : -1; bHi_ = pulse_;
    nextP = (bLo_ + bHi_) / 2;
  } else if (nTests_ >= 2 && !flipped_ && fabs(rate) > fabs(prevR_) + 2.0f) {
    // Creeping clearly faster: searching the wrong way. Only compared from the
    // third test on - the first one starts from rest and still accelerates.
    dir_ = -dir_;
    flipped_ = true;
    prevP_ = origin_;
    prevR_ = rate0_;
    nextP = origin_ + dir_ * (int16_t)SCAL_NEUTRAL_STEP_US;
  } else {
    if (!hasPrev_) rate0_ = rate;
    hasPrev_ = true;
    prevP_ = pulse_;
    prevR_ = rate;
    nextP = pulse_ + dir_ * (int16_t)SCAL_NEUTRAL_STEP_US;
  }
  nTests_++;
  if (abs(nextP - origin_) > SCAL_NEUTRAL_RANGE_US) {
    fail(F("no still pulse found within +-150 us of the stop pulse (set one with 'cal servo N stop 90')"));
    return;
  }
  beginNeutralTest(nextP, now);
}

// ---------------------------------------------------------------------------
// 2./3. Breakaway ramps
// ---------------------------------------------------------------------------
void ServoCalibrator::beginRamp(int8_t dir, uint32_t now) {
  phase_ = PH_RAMP;
  rampDir_ = dir;
  k_ = SCAL_RAMP_STEP_US;
  kStart_ = 0;
  sumA_ = 0;
  nA_ = 0;
  refSet_ = false;
  aStart_ = sensor_->angle();
  lastStepMs_ = now;
  setPulse(neutral_ + dir * k_);
}

void ServoCalibrator::enterRest(Next next, uint32_t now) {
  next_ = next;
  phase_ = PH_REST;
  t0_ = now;
  stillTiming_ = false;
  setPulse(neutral_);
}

void ServoCalibrator::afterRest(uint32_t now) {
  switch (next_) {
    case NEXT_RAMP_DOWN: beginRamp(-1, now); break;
    case NEXT_EVALUATE:  evaluateRamps(now); break;
    case NEXT_GAIN2:     beginGain((int8_t)-gainFirst_, now); break;
    default:             finish(); break;
  }
}

void ServoCalibrator::evaluateRamps(uint32_t now) {
  if (!found_[0] && !found_[1]) { failNoMotion(); return; }
  if (!found_[0] || !found_[1]) { failOneSided(found_[0]); return; }
  if (moveDir_[0] == moveDir_[1]) {
    fail(F("the joint moved the same way above and below the still pulse - check the pot coupling"));
    return;
  }
  cfg_->stopPWM = (uint16_t)neutral_;
  cfg_->inverted = moveDir_[0] < 0 ? 1 : 0;
  // index 0 = pulse above neutral; "up" = towards +angle
  cfg_->effortUp   = cfg_->inverted ? effPwm_[1] : effPwm_[0];
  cfg_->effortDown = cfg_->inverted ? effPwm_[0] : effPwm_[1];
  const int16_t span = max((int16_t)300, (int16_t)(max(effPwm_[0], effPwm_[1]) + 100));
  cfg_->minPWM = (uint16_t)max((int16_t)SERVO_PWM_ABS_MIN, (int16_t)(neutral_ - span));
  cfg_->maxPWM = (uint16_t)min((int16_t)SERVO_PWM_ABS_MAX, (int16_t)(neutral_ + span));
  // Speed tests: first towards the middle of the range, then back.
  const float mid = (cfg_->minAngle + cfg_->maxAngle) * 0.5f;
  const int8_t wantAngleDir = sensor_->angle() > mid ? -1 : 1;
  gainFirst_ = (int8_t)((cfg_->inverted ? -1 : 1) * wantAngleDir);   // pulse direction
  beginGain(gainFirst_, now);
}

// ---------------------------------------------------------------------------
// 4. Speed tests -> feed-forward gain
// ---------------------------------------------------------------------------
void ServoCalibrator::beginGain(int8_t pwmDir, uint32_t now) {
  phase_ = PH_GAIN;
  rampDir_ = pwmDir;
  t0_ = now;
  aStart_ = sensor_->angle();
  measuring_ = false;
  setPulse(neutral_ + pwmDir * (int16_t)(effPwm_[pwmDir > 0 ? 0 : 1] + SCAL_GAIN_US));
}

void ServoCalibrator::finish() {
  servo_->stop();
  const float mean = (fabs(gainSpeed_[0]) + fabs(gainSpeed_[1])) * 0.5f;
  cfg_->ffGain = mean > 1.0f ? (float)SCAL_GAIN_US / mean : 0.0f;
  const bool capped = cfg_->ffGain > SCAL_FF_GAIN_MAX;
  if (capped) cfg_->ffGain = SCAL_FF_GAIN_MAX;
  phase_ = PH_DONE;
  Serial.print(F("Servo ")); Serial.print(index_ + 1);
  Serial.print(F(": stopPWM=")); Serial.print(cfg_->stopPWM);
  Serial.print(F(" us (write ")); Serial.print(usToWrite((int16_t)cfg_->stopPWM), 1);
  Serial.print(F("), effortUp=")); Serial.print(cfg_->effortUp);
  Serial.print(F(" us, effortDown=")); Serial.print(cfg_->effortDown);
  Serial.print(F(" us, inverted=")); Serial.print(cfg_->inverted);
  Serial.print(F(", ffGain=")); Serial.print(cfg_->ffGain, 3); Serial.println(F(" us/(deg/s)"));
  if (capped) Serial.println(F("  note: very slow in the speed test - feed-forward limited (adjust: cal servo N ff <x>)"));
  Serial.println(F("Use 'cal save' to store in EEPROM."));
}

// ---------------------------------------------------------------------------
bool ServoCalibrator::update(uint32_t now) {
  if (!isRunning()) return false;
  if (!sensor_->isValid()) { fail(F("pot sensor became invalid (noise / GND?)")); return false; }
  const float a = sensor_->angle();
  if (a < cfg_->minAngle + SCAL_GUARD_DEG || a > cfg_->maxAngle - SCAL_GUARD_DEG) {
    fail(F("joint came within 3 deg of a limit - move it to mid-range and retry"));
    return false;
  }
  if (!servo_->isActive()) { fail(F("servo stopped externally")); return false; }
  if (now - lastVMs_ >= 100) {                     // speed over 100 ms: pot noise ~ +-1 deg/s
    vEst_ = (a - lastA_) * 1000.0f / (float)(now - lastVMs_);
    lastA_ = a;
    lastVMs_ = now;
  }
  const uint32_t elapsed = now - t0_;

  switch (phase_) {
    case PH_NEUTRAL: {
      float rate;
      if (elapsed >= 100 && fabs(a - aStart_) > SCAL_TEST_TRAVEL_DEG) {
        rate = (a - aStart_) * 1000.0f / (float)elapsed;          // clearly creeping: cut short
      } else if (!measuring_) {
        if (elapsed >= SCAL_SETTLE_MS) { measuring_ = true; tMeasure_ = now; a0_ = a; }
        return true;
      } else if (now - tMeasure_ >= SCAL_TEST_MS) {
        rate = (a - a0_) * 1000.0f / (float)(now - tMeasure_);
      } else {
        return true;
      }
      const bool still = fabs(rate) < SCAL_STILL_DEG_S;
      Serial.print(F("  check ")); Serial.print(pulse_); Serial.print(F(" us  "));
      if (rate >= 0) Serial.print('+');
      Serial.print(rate, 1); Serial.println(still ? F(" deg/s  still") : F(" deg/s  creeping"));
      onNeutralResult(rate, still, now);
      break;
    }

    case PH_RAMP: {
      // Motion is judged on the mean angle of each ramp step (~60 pot samples),
      // so single noisy readings cannot fake a breakaway.
      sumA_ += a;
      nA_++;
      if (now - lastStepMs_ < SCAL_RAMP_STEP_MS) break;
      const float mean = sumA_ / (float)nA_;
      sumA_ = 0;
      nA_ = 0;
      if (!refSet_) { refA_ = mean; refSet_ = true; }
      const float moved = mean - refA_;
      const uint8_t side = rampDir_ > 0 ? 0 : 1;
      if (kStart_ == 0 && fabs(moved) >= SCAL_START_DEG) kStart_ = k_;   // first visible motion
      if (fabs(moved) >= SCAL_MOVE_DEG) {                                  // confirmed
        found_[side] = true;
        effPwm_[side] = (uint16_t)max(1, (kStart_ ? kStart_ : k_) - (int16_t)SCAL_RAMP_STEP_US);
        moveDir_[side] = moved > 0 ? 1 : -1;
        Serial.print(F("  ramp ")); Serial.print(rampDir_ > 0 ? '+' : '-');
        Serial.print(F(" moves at ")); Serial.print(pulse_); Serial.print(F(" us ("));
        Serial.print(rampDir_ > 0 ? '+' : '-'); Serial.print(k_); Serial.print(F(" us), joint "));
        Serial.println(moved > 0 ? F("+") : F("-"));
        phase_ = PH_BRAKE;                         // counter-pulse to stop a coasting joint
        t0_ = now;
        setPulse(neutral_ - rampDir_ * k_);
        break;
      }
      {
        lastStepMs_ = now;
        k_ += SCAL_RAMP_STEP_US;
        if (k_ > (int16_t)SCAL_RAMP_MAX_US) {
          found_[side] = false;
          Serial.print(F("  ramp ")); Serial.print(rampDir_ > 0 ? '+' : '-');
          Serial.print(F(" no motion up to ")); Serial.print(rampDir_ > 0 ? '+' : '-');
          Serial.print(SCAL_RAMP_MAX_US); Serial.println(F(" us"));
          enterRest(rampDir_ > 0 ? NEXT_RAMP_DOWN : NEXT_EVALUATE, now);
          break;
        }
        setPulse(neutral_ + rampDir_ * k_);
        if (k_ % 40 == 0) {                        // progress line every 40 us
          Serial.print(F("  ramp ")); Serial.print(rampDir_ > 0 ? '+' : '-');
          Serial.print(F(" ")); Serial.print(pulse_); Serial.println(F(" us ..."));
        }
      }
      break;
    }

    case PH_BRAKE: {
      const uint8_t side = rampDir_ > 0 ? 0 : 1;
      if (vEst_ * moveDir_[side] < 3.0f || elapsed >= SCAL_BRAKE_MAX_MS)
        enterRest(rampDir_ > 0 ? NEXT_RAMP_DOWN : NEXT_EVALUATE, now);
      break;
    }

    case PH_REST:
      // Still = moved less than SCAL_REST_TOL_DEG within SCAL_REST_MS (displacement,
      // robust against pot noise).
      if (!stillTiming_) { stillTiming_ = true; stillSinceMs_ = now; restA0_ = a; }
      else if (now - stillSinceMs_ >= SCAL_REST_MS) {
        if (fabs(a - restA0_) <= SCAL_REST_TOL_DEG) { afterRest(now); break; }
        stillSinceMs_ = now;                       // still moving: next window
        restA0_ = a;
      }
      if (elapsed > SCAL_REST_TIMEOUT_MS) {
        fail(F("the joint keeps moving at the still pulse (swinging / falling under its own weight) - "
               "support the arm and retry"));
        return false;
      }
      break;

    case PH_GAIN: {
      float speed;
      if (elapsed >= 100 && fabs(a - aStart_) > SCAL_GAIN_TRAVEL_DEG) {
        speed = measuring_ && now - tMeasure_ >= 50 ? (a - a0_) * 1000.0f / (float)(now - tMeasure_)
                                                    : (a - aStart_) * 1000.0f / (float)elapsed;
      } else if (!measuring_) {
        if (elapsed >= 120) { measuring_ = true; tMeasure_ = now; a0_ = a; }
        return true;
      } else if (now - tMeasure_ >= SCAL_GAIN_MS) {
        speed = (a - a0_) * 1000.0f / (float)(now - tMeasure_);
      } else {
        return true;
      }
      gainSpeed_[rampDir_ > 0 ? 0 : 1] = speed;
      Serial.print(F("  speed test ")); Serial.print(pulse_); Serial.print(F(" us  "));
      if (speed >= 0) Serial.print('+');
      Serial.print(speed, 1); Serial.println(F(" deg/s"));
      enterRest(rampDir_ == gainFirst_ ? NEXT_GAIN2 : NEXT_FINISH, now);
      break;
    }

    default:
      break;
  }
  return isRunning();
}
