#include "StepperController.h"
#include <avr/interrupt.h>

// ---- state shared with the ISR --------------------------------------------
namespace {
volatile int32_t s_position = 0;
volatile int32_t s_target = 0;
volatile int32_t s_minPos = -2000000000L;
volatile int32_t s_maxPos = 2000000000L;
volatile int8_t  s_dir = 0;          // requested direction: -1, 0 (no pulses), +1
volatile int8_t  s_dirApplied = 0;   // direction currently on the DIR pin
volatile bool    s_stopAtTarget = false;
volatile bool    s_invertDir = false;
volatile uint8_t* s_stepPort = nullptr;
volatile uint8_t* s_dirPort = nullptr;
uint8_t s_stepMask = 0;
uint8_t s_dirMask = 0;
}

// One step per timer period. Runs with interrupts disabled (~6 us).
// STEP is on PORTE (with Serial0), DIR and ENA share PORTH with servos 3/4
// (D8/D9) and Serial2. All main-code writes to these ports use digitalWrite(),
// which is interrupt-safe, and the Servo ISR cannot interrupt this one, so the
// read-modify-write below cannot corrupt the other pins.
ISR(TIMER3_CAPT_vect) {
  const int8_t d = s_dir;
  if (d == 0) return;
  if (d != s_dirApplied) {
    // Change DIR and skip this period: guarantees the TB6600 DIR setup time
    // (>= 5 us) before the next STEP edge (one period >= 250 us).
    const bool level = (d > 0) != s_invertDir;
    if (level) *s_dirPort |= s_dirMask; else *s_dirPort &= (uint8_t)~s_dirMask;
    s_dirApplied = d;
    return;
  }
  const int32_t p = s_position;
  if (d > 0) {
    if (p >= s_maxPos) return;
    if (s_stopAtTarget && p >= s_target) return;
  } else {
    if (p <= s_minPos) return;
    if (s_stopAtTarget && p <= s_target) return;
  }
  // Pulse = optocoupler on for STEPPER_PULSE_US (TB6600 needs >= 2.5 us).
  if (STEPPER_COMMON_ANODE) *s_stepPort &= (uint8_t)~s_stepMask;
  else                      *s_stepPort |= s_stepMask;
  s_position = p + d;
  __builtin_avr_delay_cycles((uint16_t)STEPPER_PULSE_US * (F_CPU / 1000000UL) - 8);
  if (STEPPER_COMMON_ANODE) *s_stepPort |= s_stepMask;
  else                      *s_stepPort &= (uint8_t)~s_stepMask;
}

void StepperController::begin() {
  digitalWrite(PIN_ENABLE, STEPPER_ENA_OFF);  // driver disabled (level set before output)
  pinMode(PIN_ENABLE, OUTPUT);
  digitalWrite(PIN_STEP, STEPPER_PUL_IDLE);
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  digitalWrite(PIN_DIR, LOW);
  enabled_ = false;

  s_stepPort = portOutputRegister(digitalPinToPort(PIN_STEP));
  s_stepMask = digitalPinToBitMask(PIN_STEP);
  s_dirPort  = portOutputRegister(digitalPinToPort(PIN_DIR));
  s_dirMask  = digitalPinToBitMask(PIN_DIR);
  s_dirApplied = s_invertDir ? 1 : -1;      // DIR LOW == this direction

  const uint8_t sreg = SREG;
  cli();
  TCCR3A = 0;
  TCCR3B = 0;
  TCNT3  = 0;
  ICR3   = 0xFFFF;
  TCCR3B = _BV(WGM33) | _BV(WGM32) | _BV(CS31) | _BV(CS30); // mode 12, clk/64
  TIFR3  = _BV(ICF3);
  TIMSK3 = _BV(ICIE3);
  SREG = sreg;
  lastUpdateUs_ = micros();
}

void StepperController::enable() {
  digitalWrite(PIN_ENABLE, STEPPER_ENA_ON);
  enabled_ = true;
}

void StepperController::disable() {
  haltNow();
  digitalWrite(PIN_ENABLE, STEPPER_ENA_OFF);
  enabled_ = false;
}

void StepperController::setMaxSpeed(float sps) {
  if (sps < STEPPER_MIN_SPS) sps = STEPPER_MIN_SPS;
  if (sps > STEPPER_ABS_MAX_SPS) sps = STEPPER_ABS_MAX_SPS;
  maxSpeed_ = sps;
}

void StepperController::setAcceleration(float sps2) {
  if (sps2 < 1.0f) sps2 = 1.0f;
  accel_ = sps2;
}

void StepperController::setLimits(int32_t minPos, int32_t maxPos) {
  minPos_ = minPos;
  maxPos_ = maxPos;
  const uint8_t sreg = SREG;
  cli();
  s_minPos = minPos;
  s_maxPos = maxPos;
  SREG = sreg;
}

void StepperController::setDirectionInverted(bool inv) {
  const uint8_t sreg = SREG;
  cli();
  if (s_invertDir != inv) {
    s_invertDir = inv;
    s_dirApplied = 0; // force DIR pin rewrite before the next step
  }
  SREG = sreg;
}

void StepperController::setCurrentPosition(int32_t pos) {
  const uint8_t sreg = SREG;
  cli();
  s_position = pos;
  s_target = pos;
  s_dir = 0;
  SREG = sreg;
  target_ = pos;
  speed_ = 0;
  velocityCmd_ = 0;
}

int32_t StepperController::currentPosition() const {
  const uint8_t sreg = SREG;
  cli();
  const int32_t p = s_position;
  SREG = sreg;
  return p;
}

void StepperController::moveTo(int32_t target) {
  if (target < minPos_) target = minPos_;
  if (target > maxPos_) target = maxPos_;
  target_ = target;
  mode_ = MODE_POSITION;
}

void StepperController::move(int32_t relative) {
  moveTo(currentPosition() + relative);
}

void StepperController::setVelocity(float sps) {
  if (sps > maxSpeed_) sps = maxSpeed_;
  if (sps < -maxSpeed_) sps = -maxSpeed_;
  velocityCmd_ = sps;
  mode_ = MODE_VELOCITY;
}

bool StepperController::isMoving() const {
  if (speed_ != 0.0f) return true;
  return mode_ == MODE_POSITION && currentPosition() != target_;
}

void StepperController::stop() {
  if (mode_ == MODE_VELOCITY) { velocityCmd_ = 0; return; }
  const float stopDist = speed_ * speed_ / (2.0f * accel_);
  const int32_t pos = currentPosition();
  moveTo(speed_ > 0 ? pos + (int32_t)(stopDist + 1) : (speed_ < 0 ? pos - (int32_t)(stopDist + 1) : pos));
}

void StepperController::haltNow() {
  const uint8_t sreg = SREG;
  cli();
  s_dir = 0;
  SREG = sreg;
  speed_ = 0;
  velocityCmd_ = 0;
  target_ = currentPosition();
}

void StepperController::applyStepRate(float sps, bool stopAtTarget) {
  int8_t dir = 0;
  uint16_t ticks = 0xFFFF;
  if (sps > 0.0f) dir = 1;
  else if (sps < 0.0f) dir = -1;
  if (dir != 0) {
    const float t = STEPPER_TIMER_HZ / fabs(sps);
    const float minTicks = STEPPER_TIMER_HZ / STEPPER_ABS_MAX_SPS;
    ticks = t < minTicks ? (uint16_t)minTicks : (t > 65535.0f ? 0xFFFF : (uint16_t)t);
  }
  const uint8_t sreg = SREG;
  cli();
  s_dir = dir;
  s_stopAtTarget = stopAtTarget;
  s_target = target_;
  ICR3 = ticks;                         // not double-buffered in mode 12:
  if (TCNT3 >= ticks) TCNT3 = 0;        // avoid running past TOP to 0xFFFF
  SREG = sreg;
}

void StepperController::update() {
  const uint32_t nowUs = micros();
  const uint32_t elapsed = nowUs - lastUpdateUs_;
  if (elapsed < STEPPER_PROFILE_PERIOD_US) return;
  lastUpdateUs_ = nowUs;
  float dt = elapsed * 1e-6f;
  if (dt > 0.02f) dt = 0.02f;

  if (!enabled_) {
    speed_ = 0;
    applyStepRate(0, false);
    return;
  }

  const int32_t pos = currentPosition();
  int32_t dist = 0;
  float desired;
  if (mode_ == MODE_POSITION) {
    dist = target_ - pos;
    if (dist == 0) {
      desired = 0;
    } else {
      // Highest speed from which we can still stop at the target.
      const float vStop = sqrtf(2.0f * accel_ * (float)labs(dist));
      desired = vStop < maxSpeed_ ? vStop : maxSpeed_;
      if (dist < 0) desired = -desired;
    }
  } else {
    desired = velocityCmd_;
  }

  // Acceleration limit.
  const float dv = accel_ * dt;
  if (desired > speed_ + dv) speed_ += dv;
  else if (desired < speed_ - dv) speed_ -= dv;
  else speed_ = desired;

  // Hard limits.
  if ((speed_ > 0 && pos >= maxPos_) || (speed_ < 0 && pos <= minPos_)) speed_ = 0;

  float out = speed_;
  bool stopAtTarget = false;
  if (mode_ == MODE_POSITION) {
    if (dist == 0) {
      speed_ = 0;
      out = 0;
    } else {
      if (fabs(out) < STEPPER_MIN_SPS) out = dist > 0 ? STEPPER_MIN_SPS : -STEPPER_MIN_SPS;
      // Only stop exactly on the target while moving towards it; when the
      // target jumped behind us we decelerate first (overshoot is allowed).
      stopAtTarget = (out > 0) == (dist > 0);
    }
  } else if (fabs(out) < STEPPER_MIN_SPS) {
    out = desired > 0.5f ? STEPPER_MIN_SPS : (desired < -0.5f ? -STEPPER_MIN_SPS : 0.0f);
  }
  applyStepRate(out, stopAtTarget);
}
