#include "RobotController.h"
#include <Wire.h>
#include <EEPROM.h>

extern int __heap_start, *__brkval;
static int freeRam() {
  int v;
  return (int)((intptr_t)&v - (__brkval == 0 ? (intptr_t)&__heap_start : (intptr_t)__brkval));
}

RobotController::RobotController() : console_(*this) {}

// =============================================================================
// Start-up
// =============================================================================
void RobotController::begin() {
  // Actuators safe first: TB6600 disabled, no servo pulses.
  stepper_.begin();

  Serial.begin(115200);
  Serial.println();
  Serial.println(F("=== " FW_NAME " ==="));
  Serial.println(F("Firmware " FW_VERSION " - Arduino Mega 2560"));
  Serial.println();

  const CalibrationStore::LoadResult calRes = cal_.load();
  Serial.print(F("EEPROM calibration: "));
  if (calRes == CalibrationStore::LOAD_OK) Serial.println(F("loaded"));
  else if (calRes == CalibrationStore::LOAD_MIGRATED)
    Serial.println(F("converted from firmware 1.x and saved (pots, limits, zero, servos kept; redo 'cal step auto')"));
  else Serial.println(F("NOT FOUND - defaults loaded (robot is NOT calibrated)"));

  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) {
    pots_[i].begin(PIN_POT[i], &cal_.data.pot[i]);
    servos_[i].begin(i, PIN_SERVO[i], &cal_.data.servo[i], &pots_[i]);
  }

  Wire.begin();
  Wire.setClock(ENC_I2C_CLOCK_HZ);
  Wire.setWireTimeout(ENC_I2C_TIMEOUT_US, true); // a stuck bus can never hang the loop
  encoderPresent_ = enc_.begin(&cal_.data.enc);

  base_.begin(&stepper_, &enc_, &cal_.data.stepper);
  keypad_.begin();

  // Bounded sensor warm-up (~200 ms) so validity flags are meaningful.
  const uint32_t t0 = millis();
  uint32_t last = 0;
  while (millis() - t0 < 200) {
    if (millis() - last >= SENSOR_PERIOD_MS) {
      last = millis();
      for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) pots_[i].update();
      enc_.update();
    }
  }
  enc_.updateStatus();

  const bool sdOk = sd_.begin();
  Serial.print(F("SD: "));
  Serial.println(sdOk ? F("OK") : F("NOT AVAILABLE (teaching/playback disabled until 'sd')"));
  if (sdOk) sd_.loadLast();
  loadMedium();

  Serial.print(F("AS5600: "));
  if (!encoderPresent_) Serial.println(F("NOT RESPONDING"));
  else if (!enc_.magnetOk()) Serial.println(F("NO MAGNET"));
  else if (!enc_.isValid()) Serial.println(F("INVALID"));
  else Serial.println(F("OK"));

  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) {
    Serial.print(F("POT")); Serial.print(i + 1); Serial.print(F(": "));
    if (pots_[i].isValid()) Serial.println(F("OK"));
    else { Serial.print(F("FAULT - ")); Serial.println(potIssueName(pots_[i].lastIssue())); }
  }
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) sensorWarned_[j] = !jointValid(j);

  if (!cal_.isComplete()) {
    Serial.print(F("Calibration incomplete (flags 0x"));
    Serial.print(cal_.data.flags, HEX);
    Serial.println(F(") - playback disabled. Type 'cal show'."));
  }

  state_ = SystemState::IDLE;
  Serial.println();
  Serial.print(F("System state: ")); Serial.println(stateName(state_));
  Serial.print(F("Last trajectory: "));
  if (sd_.hasLast()) { Serial.print('/'); Serial.println(sd_.lastName()); }
  else Serial.println(F("none"));
  printMedium();
  Serial.println(F("Keys: 1=teach 2=stop teach 3=play #=STOP *=cancel A=status B=medium SD/EEPROM. Type 'help'."));
  lastSensorMs_ = lastEncStatusMs_ = loopWindowStartMs_ = millis();
  lastLoopUs_ = micros();
}

// =============================================================================
// Joint helpers
// =============================================================================
float RobotController::jointAngle(uint8_t j) const {
  return j < NUM_SERVO_JOINTS ? pots_[j].angle() : enc_.getFilteredAngle();
}
bool RobotController::jointValid(uint8_t j) const {
  return j < NUM_SERVO_JOINTS ? pots_[j].isValid() : enc_.isValid();
}
float RobotController::jointMin(uint8_t j) const {
  return j < NUM_SERVO_JOINTS ? cal_.data.servo[j].minAngle : cal_.data.stepper.minAngle;
}
float RobotController::jointMax(uint8_t j) const {
  return j < NUM_SERVO_JOINTS ? cal_.data.servo[j].maxAngle : cal_.data.stepper.maxAngle;
}
bool RobotController::axisActive(uint8_t j) const {
  return j < NUM_SERVO_JOINTS ? servos_[j].isActive() : base_.isActive();
}
bool RobotController::anyAxisActive() const {
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) if (axisActive(j)) return true;
  return false;
}

// =============================================================================
// Loop stages
// =============================================================================
void RobotController::updateKeypad() {
  const char key = keypad_.getKey();
  if (key) handleKey(key);
}

void RobotController::updateConsole() { console_.update(); }

void RobotController::updatePositionSensors() {
  const uint32_t now = millis();
  if (now - lastSensorMs_ < SENSOR_PERIOD_MS) return;
  lastSensorMs_ = now;
  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) pots_[i].update();
}

void RobotController::updateEncoder() {
  const uint32_t now = millis();
  // Back off while the bus itself is failing: each failed transfer can cost up
  // to the Wire timeout, which must not starve the keypad / control loops.
  const bool busDown = !enc_.isValid() && !enc_.lastReadOk();
  const uint16_t period = busDown ? 50 : SENSOR_PERIOD_MS;
  if (now - lastEncMs_ >= period) {
    lastEncMs_ = now;
    enc_.update();
  }
  if (now - lastEncStatusMs_ >= ENCODER_STATUS_PERIOD_MS) {
    lastEncStatusMs_ = now;
    enc_.updateStatus();
  }
}

void RobotController::updateSafety() {
  // 1) Faults latched by the axis controllers (stall, following, limit, sensor).
  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) {
    const FaultCode c = servos_[i].fault();
    if (c != FAULT_NONE) { servos_[i].clearFault(); enterError(c, i); return; }
  }
  const FaultCode bc = base_.fault();
  if (bc != FAULT_NONE) { base_.clearFault(); enterError(bc, BASE_JOINT); return; }

  // 2) Sensor validity. Critical whenever the joint is needed; a warning otherwise.
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) {
    if (!jointValid(j)) {
      const bool critical = state_ == SystemState::TEACHING || state_ == SystemState::PLAYBACK ||
                            axisActive(j) || (calibrating() && servoCal_.index() == j);
      if (critical) {
        enterError(j < NUM_SERVO_JOINTS ? FAULT_SENSOR_POT : FAULT_SENSOR_ENCODER, j);
        return;
      }
      if (!sensorWarned_[j]) {
        sensorWarned_[j] = true;
        Serial.print(F("WARNING: joint ")); Serial.print(j + 1); Serial.print(F(" sensor invalid - "));
        if (j < NUM_SERVO_JOINTS) Serial.println(potIssueName(pots_[j].lastIssue()));
        else Serial.println(encIssueName(enc_.lastIssue()));
      }
    } else if (sensorWarned_[j]) {
      sensorWarned_[j] = false;
      Serial.print(F("Joint ")); Serial.print(j + 1); Serial.println(F(" sensor OK again."));
    }
  }

  // 3) ERROR state: keep everything de-energised.
  if (state_ == SystemState::ERROR) stopAllActuators();
}

void RobotController::updateTeaching() {
  eepTraj_.service();   // programs queued EEPROM bytes, never waits (~3.4 ms per byte)
  if (state_ != SystemState::TEACHING) return;
  float q[NUM_JOINTS];
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) q[j] = jointAngle(j);

  if (medium_ == Medium::EEPROM_INTERNAL) {
    const EepromTrajectory::RecResult er = eepTraj_.update(millis(), q);
    if (er == EepromTrajectory::REC_FULL) {
      Serial.println(F("EEPROM full - recording stopped."));
      stopTeaching();
    } else if (er == EepromTrajectory::REC_OVERRUN) {
      Serial.println(F("Recording aborted: EEPROM write queue overrun."));
      enterError(FAULT_EEPROM_WRITE, 255);
    }
    return;
  }

  const TrajectoryRecorder::Result r = recorder_.update(millis(), q);
  if (r == TrajectoryRecorder::REC_IO_ERROR) {
    Serial.print(F("Recording aborted: ")); Serial.println(recorder_.lastError());
    sd_.markFailed();   // card state unknown: re-initialise before the next use
    enterError(FAULT_SD_WRITE, 255);
  } else if (r == TrajectoryRecorder::REC_LIMIT) {
    Serial.println(F("Maximum recording time reached."));
    stopTeaching();
  }
}

void RobotController::updatePlayback() {
  if (state_ != SystemState::PLAYBACK) return;
  const uint32_t now = millis();
  const TrajectoryPlayer::Phase ph = player_.update(now, allAxesAtTarget());

  if (ph != lastPhase_) {
    lastPhase_ = ph;
    switch (ph) {
      case TrajectoryPlayer::PH_MOVE_TO_START:
        Serial.print(F("Trajectory valid: ")); Serial.print(player_.totalSamples());
        Serial.print(F(" samples, ")); Serial.print(player_.durationMs() / 1000.0f, 2); Serial.println(F(" s"));
        if (player_.clampedSamples()) {
          Serial.print(F("WARNING: ")); Serial.print(player_.clampedSamples());
          Serial.println(F(" samples outside joint limits will be clamped."));
        }
        if (!enableAllAxes()) return;   // enterError() already called
        Serial.println(F("Moving to start position..."));
        break;
      case TrajectoryPlayer::PH_RUNNING:
        Serial.println(F("Playback running."));
        break;
      case TrajectoryPlayer::PH_SETTLING:
        Serial.println(F("Trajectory end reached, settling..."));
        break;
      case TrajectoryPlayer::PH_DONE:
        finishPlayback(player_.settleTimedOut() ? F("Playback finished (final pose not fully reached).")
                                                : F("Playback finished."));
        return;
      case TrajectoryPlayer::PH_FAILED:
        Serial.print(F("Playback failed: ")); Serial.print(player_.failReason());
        Serial.print(F(" (line ")); Serial.print(player_.failLine()); Serial.println(F(")"));
        if (player_.failure() == FAULT_SD_READ && medium_ == Medium::SD_CARD) sd_.markFailed();
        enterError(player_.failure(), 255);
        return;
      default:
        break;
    }
  }

  if (player_.targetsValid()) {
    const float* t = player_.targets();
    for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) servos_[i].setTarget(t[i]);
    base_.setTarget(t[BASE_JOINT]);
  }
}

void RobotController::updateCalibration() {
  if (servoCal_.isRunning()) {
    servoCal_.update(millis());
    if (servoCal_.succeeded()) cal_.data.flags |= CAL_SERVO(servoCal_.index());
  }
  if (base_.takeAutoCalResult()) cal_.data.flags |= CAL_STEPPER;   // "cal step auto" finished
}

void RobotController::updateServoControllers() {
  const uint32_t now = millis();
  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) servos_[i].update(now);
}

void RobotController::updateStepperController() {
  base_.update(millis());   // outer loop (AS5600) at 100 Hz
  stepper_.update();        // speed/accel profile at 1 kHz, pulses in ISR
}

void RobotController::updateDiagnostics() {
  const uint32_t nowUs = micros();
  const uint16_t dt = (uint16_t)min(nowUs - lastLoopUs_, 65535UL);
  lastLoopUs_ = nowUs;
  if (dt > loopMaxUs_) loopMaxUs_ = dt;
  loopCount_++;
  const uint32_t now = millis();
  if (now - loopWindowStartMs_ >= 1000) {
    loopRateHz_ = (uint16_t)min(loopCount_, 65535UL);
    loopCount_ = 0;
    loopWindowStartMs_ = now;
  }

  if (monitorPeriodMs_ == 0 || now - lastMonitorMs_ < monitorPeriodMs_) return;
  lastMonitorMs_ = now;
  // "label:value" pairs work with the Arduino IDE Serial Plotter.
  if (monitorRaw_) {               // raw pot counts: for checking a pot and for "cal pot"
    for (uint8_t j = 0; j < NUM_SERVO_JOINTS; ++j) {
      Serial.print('R'); Serial.print(j + 1); Serial.print(':'); Serial.print(pots_[j].raw()); Serial.print(' ');
    }
    Serial.print(F("J5:")); Serial.println(jointAngle(BASE_JOINT), 2);
    return;
  }
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) {
    Serial.print('J'); Serial.print(j + 1); Serial.print(':'); Serial.print(jointAngle(j), 2); Serial.print(' ');
  }
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) {
    if (!axisActive(j)) continue;
    Serial.print('T'); Serial.print(j + 1); Serial.print(':');
    Serial.print(j < NUM_SERVO_JOINTS ? servos_[j].shapedTarget() : base_.shapedTarget(), 2);
    Serial.print(' ');
  }
  Serial.println();
}

// =============================================================================
// Keypad
// =============================================================================
void RobotController::handleKey(char key) {
  if (key == '#') { emergencyStop(); return; }   // always first, in every state
  Serial.print(F("[key ")); Serial.print(key); Serial.println(F("]"));
  switch (key) {
    case '1':
      if (state_ == SystemState::IDLE) startTeaching();
      else Serial.println(F("'1' ignored: teaching can only start from IDLE."));
      break;
    case '2':
      if (state_ == SystemState::TEACHING) stopTeaching();
      else Serial.println(F("'2' ignored: not teaching."));
      break;
    case '3':
      if (state_ == SystemState::IDLE) startPlayback();
      else Serial.println(F("'3' ignored: playback can only start from IDLE."));
      break;
    case '*':
      cancel();
      break;
    case 'A':
      printStatus();
      break;
    case 'B':
      if (state_ == SystemState::IDLE)
        selectMedium(medium_ == Medium::SD_CARD ? Medium::EEPROM_INTERNAL : Medium::SD_CARD);
      else Serial.println(F("'B' ignored: the medium can only be changed in IDLE."));
      break;
    default:
      Serial.println(F("Key has no function."));
      break;
  }
}

// =============================================================================
// State transitions
// =============================================================================
bool RobotController::checkSensors(bool report) {
  bool ok = true;
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) {
    if (!jointValid(j)) {
      ok = false;
      if (!report) continue;
      Serial.print(F("  joint ")); Serial.print(j + 1); Serial.print(F(" sensor invalid: "));
      if (j < NUM_SERVO_JOINTS) {
        Serial.print(potIssueName(pots_[j].lastIssue()));
        Serial.print(F(", raw ")); Serial.print(pots_[j].raw());
        Serial.print(F(" (check with 'pot ")); Serial.print(j + 1); Serial.println(F("')"));
      } else {
        Serial.print(encIssueName(enc_.lastIssue()));
        Serial.println(F(" (check with 'encoder')"));
      }
    }
  }
  return ok;
}

bool RobotController::checkCalibration(bool report) {
  const uint16_t missing = (uint16_t)(CAL_ALL & ~cal_.data.flags);
  if (missing == 0) return true;
  if (report) {
    Serial.println(F("Calibration missing:"));
    for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) {
      if (missing & CAL_POT(i))   { Serial.print(F("  pot ")); Serial.print(i + 1); Serial.println(F(" (cal pot n lo/hi)")); }
      if (missing & CAL_SERVO(i)) { Serial.print(F("  servo ")); Serial.print(i + 1); Serial.println(F(" neutral (cal servo n auto)")); }
    }
    if (missing & CAL_ENC_ZERO) Serial.println(F("  AS5600 zero (cal enc zero)"));
    if (missing & CAL_STEPPER)  Serial.println(F("  stepper steps/rev + microstepping (cal step spr / micro)"));
    for (uint8_t j = 0; j < NUM_JOINTS; ++j)
      if (missing & CAL_LIMIT(j)) { Serial.print(F("  joint ")); Serial.print(j + 1); Serial.println(F(" limits (limit j min max)")); }
  }
  return false;
}

bool RobotController::startTeaching() {
  if (state_ != SystemState::IDLE) { Serial.println(F("Teaching refused: not IDLE.")); return false; }
  if (medium_ == Medium::EEPROM_INTERNAL) return startTeachingEeprom();
  if (!sd_.isReady()) {
    Serial.println(F("SD not ready, trying to re-initialise..."));
    if (!sd_.reinit()) { Serial.println(F("Teaching refused: SD card not available.")); return false; }
    sd_.loadLast();
  }
  if (!checkSensors(true)) { Serial.println(F("Teaching refused: invalid sensor(s).")); return false; }
  if ((cal_.data.flags & (CAL_POT(0) | CAL_POT(1) | CAL_POT(2) | CAL_POT(3) | CAL_ENC_ZERO)) !=
      (CAL_POT(0) | CAL_POT(1) | CAL_POT(2) | CAL_POT(3) | CAL_ENC_ZERO)) {
    Serial.println(F("WARNING: sensors not fully calibrated - recorded angles may be meaningless."));
  }

  // Release all actuators so the arm can be moved by hand.
  servoCal_.abort();
  stopAllActuators();

  if (!recorder_.start(sd_, cal_.data.samplePeriodMs, millis())) {
    Serial.print(F("Teaching refused: ")); Serial.println(recorder_.lastError());
    sd_.markFailed();   // e.g. card pulled since the last access: re-init next time
    return false;
  }
  state_ = SystemState::TEACHING;
  Serial.print(F("Teaching started: /")); Serial.print(recorder_.fileName());
  Serial.print(F(" @ ")); Serial.print(cal_.data.samplePeriodMs); Serial.println(F(" ms"));
  Serial.println(F("Move the arm by hand. Press 2 to save, * to discard, # to stop."));
  return true;
}

bool RobotController::stopTeaching() {
  if (state_ != SystemState::TEACHING) return false;
  if (medium_ == Medium::EEPROM_INTERNAL) return stopTeachingEeprom();
  const uint32_t samples = recorder_.samples();
  const uint16_t overruns = recorder_.overruns();
  char name[13];
  strncpy(name, recorder_.fileName(), sizeof(name));
  const TrajectoryRecorder::FinishResult r = recorder_.finish(sd_);
  switch (r) {
    case TrajectoryRecorder::FIN_OK:
      state_ = SystemState::IDLE;
      Serial.println(F("Teaching stopped."));
      Serial.print(F("Trajectory saved: /")); Serial.println(name);
      Serial.print(F("  samples: ")); Serial.print(samples);
      Serial.print(F(", timing overruns: ")); Serial.println(overruns);
      return true;
    case TrajectoryRecorder::FIN_TOO_SHORT:
      state_ = SystemState::IDLE;
      Serial.println(F("Teaching stopped: recording too short, discarded."));
      return false;
    case TrajectoryRecorder::FIN_VERIFY_FAILED:
      Serial.println(F("Teaching stopped: file verification FAILED - not marked as last trajectory."));
      break;
    case TrajectoryRecorder::FIN_LAST_FAILED:
      Serial.println(F("Teaching stopped: file saved but LAST.TXT could not be updated."));
      break;
    default:
      Serial.println(F("Teaching stopped: SD write FAILED - recording discarded."));
      break;
  }
  sd_.markFailed();
  enterError(FAULT_SD_WRITE, 255);
  return false;
}

bool RobotController::startPlayback() {
  if (state_ != SystemState::IDLE) { Serial.println(F("Playback refused: not IDLE.")); return false; }
  TrajectorySource* src = &eepTraj_;
  if (medium_ == Medium::SD_CARD) {
    if (!sd_.isReady()) {
      Serial.println(F("SD not ready, trying to re-initialise..."));
      if (!sd_.reinit()) { Serial.println(F("Playback refused: SD card not available.")); return false; }
      sd_.loadLast();
    }
    if (!sd_.hasLast()) { Serial.println(F("Playback refused: no valid trajectory on the SD card yet.")); return false; }
    csvSource_.setFile(sd_.lastName());
    src = &csvSource_;
  } else if (!eepTraj_.readHeader(nullptr, nullptr)) {
    Serial.println(F("Playback refused: no trajectory stored in the Arduino EEPROM (B = switch to SD)."));
    return false;
  }
  if (!checkCalibration(true)) { Serial.println(F("Playback refused: robot not fully calibrated.")); return false; }
  if (!checkSensors(true)) { Serial.println(F("Playback refused: invalid sensor(s).")); return false; }

  servoCal_.abort();
  stopAllActuators();

  float qMin[NUM_JOINTS], qMax[NUM_JOINTS];
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) { qMin[j] = jointMin(j); qMax[j] = jointMax(j); }
  if (!player_.start(src, qMin, qMax)) {
    Serial.print(F("Playback refused: ")); Serial.println(player_.failReason());
    player_.abort();
    return false;
  }
  lastPhase_ = TrajectoryPlayer::PH_VALIDATING;
  state_ = SystemState::PLAYBACK;
  Serial.print(F("Playback: validating "));
  if (medium_ == Medium::SD_CARD) Serial.print('/');
  Serial.print(src->name()); Serial.println(F(" ..."));
  return true;
}

bool RobotController::enableAllAxes() {
  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) {
    if (!servos_[i].enableClosedLoop()) {
      Serial.print(F("Joint ")); Serial.print(i + 1);
      Serial.println(F(" cannot be enabled (sensor invalid or joint outside its limits)."));
      enterError(pots_[i].isValid() ? FAULT_LIMIT : FAULT_SENSOR_POT, i);
      return false;
    }
  }
  if (!base_.enableClosedLoop()) {
    Serial.println(F("Joint 5 cannot be enabled (AS5600 invalid or base outside its limits)."));
    enterError(enc_.isValid() ? FAULT_LIMIT : FAULT_SENSOR_ENCODER, BASE_JOINT);
    return false;
  }
  return true;
}

bool RobotController::allAxesAtTarget() const {
  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) if (!servos_[i].atTarget()) return false;
  return base_.atTarget();
}

void RobotController::finishPlayback(const __FlashStringHelper* msg) {
  player_.abort();
  stopAllActuators();
  state_ = SystemState::IDLE;
  Serial.println(msg);
}

void RobotController::stopPlayback() {
  if (state_ != SystemState::PLAYBACK) return;
  finishPlayback(F("Playback stopped."));
}

void RobotController::cancel() {
  switch (state_) {
    case SystemState::TEACHING:
      abortRecordings();
      state_ = SystemState::IDLE;
      Serial.println(F("Teaching cancelled, recording discarded."));
      break;
    case SystemState::PLAYBACK:
      stopPlayback();
      break;
    case SystemState::ERROR:
      resetError();
      break;
    default:
      if (anyAxisActive() || calibrating()) { servoCal_.abort(); stopAllActuators(); Serial.println(F("Motion cancelled.")); }
      else Serial.println(F("Nothing to cancel (state IDLE)."));
      break;
  }
}

void RobotController::stopAllActuators() {
  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) servos_[i].stop();
  base_.disable();   // halts pulses and disables the TB6600 (ENA)
}

void RobotController::releaseAll() {
  servoCal_.abort();
  stopAllActuators();
}

void RobotController::emergencyStop() {
  // 1-3: servos to calibrated stop + release, stepper halted and disabled.
  stopAllActuators();
  servoCal_.abort();
  // 4-5: stop playback / recording and close the open SD file.
  const bool wasTeaching = recorder_.isActive() || eepTraj_.isRecording();
  abortRecordings();
  player_.abort();
  // 6: back to IDLE if recoverable (an ERROR stays latched until reset).
  if (state_ != SystemState::ERROR) state_ = SystemState::IDLE;
  Serial.println(F("*** STOP (#): all motion stopped, stepper disabled ***"));
  if (wasTeaching) Serial.println(F("Recording discarded."));
  Serial.print(F("System state: ")); Serial.println(stateName(state_));
  if (state_ == SystemState::ERROR) {
    Serial.print(F("The ERROR stays latched (# only stops). Cause: ")); Serial.println(faultName(fault_));
    Serial.println(F("To clear it: press * on the keypad or type 'reset'."));
  }
}

void RobotController::enterError(FaultCode code, uint8_t joint) {
  stopAllActuators();
  servoCal_.abort();
  abortRecordings();
  player_.abort();
  if (state_ == SystemState::ERROR) return;   // keep the first (root-cause) fault
  fault_ = code;
  faultJoint_ = joint;
  state_ = SystemState::ERROR;
  Serial.println();
  Serial.print(F("!!! ERROR: ")); Serial.print(faultName(code));
  if (joint < NUM_JOINTS) { Serial.print(F(" (joint ")); Serial.print(joint + 1); Serial.print(')'); }
  Serial.println();
  Serial.println(F("All actuators stopped. Fix the cause, then press * or type 'reset'."));
}

bool RobotController::resetError() {
  if (state_ != SystemState::ERROR) { Serial.println(F("No error to reset.")); return false; }
  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) servos_[i].clearFault();
  base_.clearFault();
  fault_ = FAULT_NONE;
  faultJoint_ = 255;
  state_ = SystemState::IDLE;
  Serial.println(F("Error acknowledged. System state: IDLE"));
  if (!checkSensors(true)) Serial.println(F("WARNING: sensor(s) still invalid - teaching/playback will be refused."));
  return true;
}

// =============================================================================
// Recording medium (keypad B): SD card or the Mega's internal EEPROM
// =============================================================================
struct MediumSetting {
  uint8_t magic;
  uint8_t medium;
  uint8_t check;   // ~medium
};
static const uint8_t MEDIUM_MAGIC = 0xB5;

void RobotController::loadMedium() {
  MediumSetting s;
  EEPROM.get(EEPROM_SETTINGS_ADDR, s);
  medium_ = (s.magic == MEDIUM_MAGIC && s.check == (uint8_t)~s.medium && s.medium == (uint8_t)Medium::EEPROM_INTERNAL)
                ? Medium::EEPROM_INTERNAL : Medium::SD_CARD;
}

bool RobotController::selectMedium(Medium m) {
  if (state_ != SystemState::IDLE) { Serial.println(F("Medium can only be changed in IDLE.")); return false; }
  medium_ = m;
  const MediumSetting s = {MEDIUM_MAGIC, (uint8_t)m, (uint8_t)~(uint8_t)m};
  EEPROM.put(EEPROM_SETTINGS_ADDR, s);   // 1-2 bytes change: negligible wear
  printMedium();
  return true;
}

void RobotController::printMedium() {
  Serial.print(F("Recording medium: "));
  if (medium_ == Medium::SD_CARD) {
    Serial.print(F("SD card"));
    Serial.println(sd_.isReady() ? F("") : F(" (currently not available)"));
    return;
  }
  Serial.print(F("Arduino EEPROM (max "));
  Serial.print((EepromTrajectory::capacity() - 1) * (uint32_t)EEPROM_SAMPLE_PERIOD_MS / 1000.0f, 1);
  Serial.print(F(" s @ ")); Serial.print(1000 / EEPROM_SAMPLE_PERIOD_MS); Serial.print(F(" Hz) - "));
  uint16_t n, per;
  if (eepTraj_.readHeader(&n, &per)) {
    Serial.print(F("stored: ")); Serial.print(n); Serial.print(F(" samples, "));
    Serial.print((n - 1) * (uint32_t)per / 1000.0f, 1); Serial.println(F(" s"));
  } else {
    Serial.println(F("empty"));
  }
}

bool RobotController::startTeachingEeprom() {
  if (!checkSensors(true)) { Serial.println(F("Teaching refused: invalid sensor(s).")); return false; }
  if ((cal_.data.flags & (CAL_POT(0) | CAL_POT(1) | CAL_POT(2) | CAL_POT(3) | CAL_ENC_ZERO)) !=
      (CAL_POT(0) | CAL_POT(1) | CAL_POT(2) | CAL_POT(3) | CAL_ENC_ZERO)) {
    Serial.println(F("WARNING: sensors not fully calibrated - recorded angles may be meaningless."));
  }
  servoCal_.abort();
  stopAllActuators();
  eepTraj_.beginRecording(EEPROM_SAMPLE_PERIOD_MS, millis());
  state_ = SystemState::TEACHING;
  Serial.print(F("Teaching started: Arduino EEPROM @ ")); Serial.print(EEPROM_SAMPLE_PERIOD_MS);
  Serial.print(F(" ms, max ")); Serial.print((EepromTrajectory::capacity() - 1) * (uint32_t)EEPROM_SAMPLE_PERIOD_MS / 1000.0f, 1);
  Serial.println(F(" s (replaces the trajectory stored in EEPROM)."));
  Serial.println(F("Move the arm by hand. Press 2 to save, * to discard, # to stop."));
  return true;
}

bool RobotController::stopTeachingEeprom() {
  const uint16_t n = eepTraj_.recordedSamples();
  const EepromTrajectory::FinishResult r = eepTraj_.finishRecording();
  if (r == EepromTrajectory::FIN_OK) {
    state_ = SystemState::IDLE;
    Serial.println(F("Teaching stopped."));
    Serial.print(F("Trajectory saved: Arduino EEPROM (")); Serial.print(n); Serial.print(F(" samples, "));
    Serial.print((n - 1) * (uint32_t)eepTraj_.periodMs() / 1000.0f, 2); Serial.println(F(" s)"));
    return true;
  }
  if (r == EepromTrajectory::FIN_TOO_SHORT) {
    state_ = SystemState::IDLE;
    Serial.println(F("Teaching stopped: recording too short, discarded."));
    return false;
  }
  Serial.println(F("Teaching stopped: EEPROM read-back verification FAILED - trajectory discarded."));
  enterError(FAULT_EEPROM_WRITE, 255);
  return false;
}

void RobotController::abortRecordings() {
  recorder_.abort(true);
  eepTraj_.abortRecording();
}

void RobotController::applyCalibration() {
  base_.applyConfig();
  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) pots_[i].reset();
  enc_.resync();
}

// =============================================================================
// Status
// =============================================================================
void RobotController::printJoint(uint8_t j) {
  Serial.print(F("  J")); Serial.print(j + 1); Serial.print(F(": "));
  Serial.print(jointAngle(j), 2); Serial.print(F(" deg  "));
  Serial.print(jointValid(j) ? F("OK   ") : F("FAULT"));
  Serial.print(F("  limits [")); Serial.print(jointMin(j), 1); Serial.print(F(", "));
  Serial.print(jointMax(j), 1); Serial.print(F("]"));
  if (j < NUM_SERVO_JOINTS) {
    Serial.print(F("  raw ")); Serial.print(pots_[j].raw());
    Serial.print(F("  servo signal: "));   // the pulse output, not the servo supply
    switch (servos_[j].mode()) {
      case ServoController::MODE_OFF:         Serial.print(F("none (limp)")); break;
      case ServoController::MODE_RELEASING:   Serial.print(F("stopping")); break;
      case ServoController::MODE_RAW:
        Serial.print(F("open-loop ")); Serial.print(servos_[j].pwm()); Serial.print(F(" us"));
        break;
      case ServoController::MODE_CLOSED_LOOP:
        Serial.print(F("closed-loop tgt ")); Serial.print(servos_[j].shapedTarget(), 1);
        Serial.print(F(" pwm ")); Serial.print(servos_[j].pwm());
        break;
    }
  } else {
    Serial.print(F("  raw ")); Serial.print(enc_.lastRaw());
    Serial.print(F("  stepper "));
    Serial.print(stepper_.isEnabled() ? F("EN ") : F("dis "));
    Serial.print(F("pos ")); Serial.print(stepper_.currentPosition());
    Serial.print(F(" v ")); Serial.print(stepper_.speed(), 0);
    if (base_.mode() == BaseAxisController::MODE_CLOSED_LOOP) {
      Serial.print(F(" CL tgt ")); Serial.print(base_.shapedTarget(), 1);
      Serial.print(F(" drift ")); Serial.print(base_.driftDeg(), 2);
    }
  }
  Serial.println();
  if (!jointValid(j)) {
    Serial.print(F("      reason: "));
    if (j < NUM_SERVO_JOINTS) {
      Serial.print(potIssueName(pots_[j].lastIssue()));
      Serial.print(F(" - details: 'pot ")); Serial.print(j + 1); Serial.println(F("'"));
    } else {
      Serial.println(encIssueName(enc_.lastIssue()));
    }
  }
}

void RobotController::printStatus() {
  Serial.println(F("--- STATUS ---"));
  Serial.print(F("State: ")); Serial.print(stateName(state_));
  if (state_ == SystemState::ERROR) {
    Serial.print(F("  fault: ")); Serial.print(faultName(fault_));
    if (faultJoint_ < NUM_JOINTS) { Serial.print(F(" (joint ")); Serial.print(faultJoint_ + 1); Serial.print(')'); }
  }
  Serial.println();
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) printJoint(j);
  Serial.print(F("AS5600: "));
  if (!enc_.lastReadOk()) {
    Serial.print(F("NOT RESPONDING on I2C (check SDA=D20, SCL=D21, VCC, GND)"));
  } else {
    Serial.print(F("status 0x")); Serial.print(enc_.status(), HEX);
    Serial.print(enc_.magnetOk() ? F(" magnet OK") : F(" NO MAGNET"));
  }
  Serial.print(F(", I2C errors ")); Serial.println(enc_.errorCount());
  Serial.print(F("SD: ")); Serial.print(sd_.isReady() ? F("ready") : F("not available"));
  Serial.print(F(", last: "));
  if (sd_.hasLast()) { Serial.print('/'); Serial.println(sd_.lastName()); } else Serial.println(F("none"));
  printMedium();
  if (state_ == SystemState::TEACHING && medium_ == Medium::EEPROM_INTERNAL) {
    Serial.print(F("Recording to Arduino EEPROM: ")); Serial.print(eepTraj_.recordedSamples());
    Serial.print('/'); Serial.print(EepromTrajectory::capacity()); Serial.println(F(" samples"));
  } else if (state_ == SystemState::TEACHING) {
    Serial.print(F("Recording /")); Serial.print(recorder_.fileName()); Serial.print(F(": "));
    Serial.print(recorder_.samples()); Serial.print(F(" samples, "));
    Serial.print(recorder_.elapsedMs() / 1000.0f, 1); Serial.print(F(" s, overruns "));
    Serial.println(recorder_.overruns());
  }
  if (state_ == SystemState::PLAYBACK) {
    Serial.print(F("Playback /")); Serial.print(player_.fileName()); Serial.print(F(": phase "));
    Serial.print((int)player_.phase()); Serial.print(F(", sample ")); Serial.print(player_.playedSamples());
    Serial.print('/'); Serial.println(player_.totalSamples());
  }
  Serial.print(F("Calibration flags: 0x")); Serial.print(cal_.data.flags, HEX);
  Serial.println(cal_.isComplete() ? F(" (complete)") : F(" (INCOMPLETE)"));
  Serial.print(F("Sample period: ")); Serial.print(cal_.data.samplePeriodMs); Serial.println(F(" ms"));
  Serial.print(F("Loop: ")); Serial.print(loopRateHz_); Serial.print(F(" Hz, worst ")); Serial.print(loopMaxUs_);
  Serial.print(F(" us; free RAM ")); Serial.print(freeRam()); Serial.println(F(" B"));
  loopMaxUs_ = 0;
}
