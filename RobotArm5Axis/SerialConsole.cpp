#include "SerialConsole.h"
#include "RobotController.h"
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

static bool toLong(const char* s, long& out) {
  char* e;
  out = strtol(s, &e, 10);
  return e != s && *e == 0;
}

static bool toFloat(const char* s, float& out) {
  char* e;
  const double v = strtod(s, &e);
  if (e == s || *e != 0 || isnan(v) || isinf(v)) return false;
  out = (float)v;
  return true;
}

// Servo pulses can be given like myservo.write(angle) (0..180) or in microseconds
// (544..2400). The angle uses exactly the Servo library's own conversion:
// write(a) = map(a, 0, 180, 544, 2400), e.g. write(90) = 1472 us, write(100) = 1575 us.
static long writeAngleToUs(long angle) { return angle * (2400L - 544L) / 180L + 544L; }
static float usToWriteAngle(uint16_t us) { return ((float)us - 544.0f) * 180.0f / (2400.0f - 544.0f); }
static bool parsePulse(const char* s, long& us) {
  long v;
  if (!toLong(s, v)) return false;
  if (v >= 0 && v <= 180) { us = writeAngleToUs(v); return true; }
  if (v >= SERVO_PWM_ABS_MIN && v <= SERVO_PWM_ABS_MAX) { us = v; return true; }
  return false;
}
static void printPulse(uint16_t us) {
  Serial.print(us); Serial.print(F(" us (write ")); Serial.print(usToWriteAngle(us), 1); Serial.print(')');
}

static void err(const __FlashStringHelper* msg) {
  Serial.print(F("ERR: "));
  Serial.println(msg);
}

// -----------------------------------------------------------------------------
void SerialConsole::update() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (overflow_) err(F("command too long"));
      else if (len_ > 0) { buf_[len_] = 0; execute(buf_); }
      len_ = 0;
      overflow_ = false;
      continue;
    }
    if (len_ < sizeof(buf_) - 1) buf_[len_++] = c;
    else overflow_ = true;
  }
}

bool SerialConsole::requireQuiet() {
  if (robot_.state() != SystemState::IDLE) { err(F("only allowed in IDLE")); return false; }
  if (robot_.anyAxisActive() || robot_.calibrating()) { err(F("stop motion first ('release' or #)")); return false; }
  return true;
}

bool SerialConsole::parseJoint(const char* s, uint8_t count, uint8_t& idx) {
  long v;
  if (!s || !toLong(s, v) || v < 1 || v > count) {
    Serial.print(F("ERR: index must be 1..")); Serial.println(count);
    return false;
  }
  idx = (uint8_t)(v - 1);
  return true;
}

void SerialConsole::printHelp() {
  Serial.println(F(
    "--- COMMANDS (end with newline) ---\n"
    " help | status | mon [ms|off] | mon raw [ms] | ls | sd\n"
    " media [sd|eeprom]     recording/playback medium (keypad B toggles)\n"
    " record | stop | play | cancel | estop (#) | reset\n"
    " pot <1-4>             encoder\n"
    " servo <1-4> <p>       open-loop pulse, p = 0..180 like myservo.write(p) or 544..2400 us\n"
    " servo <1-4> stop      goto <1-5> <deg>   hold   release\n"
    " stepper <steps>       open-loop test move, reports AS5600 delta\n"
    " period [ms]           teaching sample period\n"
    " limit <1-5> <min> <max>\n"
    " cal show|save|load|defaults\n"
    " cal pot <n> lo <deg> | hi <deg> | offset <deg>\n"
    " cal servo <n>         measure stop pulse, direction, effort up/down, speed\n"
    " cal servo <n> stop <p> | range <p> <p> | dir <0|1>   (p = write-angle or us)\n"
    "               | effort <us> | up <us> | down <us> | brake <s>\n"
    "               | kp <us/deg> | db <deg> | ff <us/(deg/s)> | speed <deg/s>\n"
    " cal enc zero | dir <0|1>\n"
    " cal step auto         measure steps/degree and direction with the AS5600\n"
    " cal step spr <n> | micro <n> | gear <x> | dir <0|1> | speed <deg/s>\n"
    "          | accel <deg/s2> | kp <1/s> | db <deg>"));
}

void SerialConsole::execute(char* line) {
  for (char* p = line; *p; ++p) *p = (char)tolower(*p);
  char* tok[SERIAL_MAX_TOKENS];
  uint8_t n = 0;
  char* save = nullptr;
  for (char* t = strtok_r(line, " \t", &save); t && n < SERIAL_MAX_TOKENS; t = strtok_r(nullptr, " \t", &save))
    tok[n++] = t;
  if (n == 0) return;
  for (uint8_t i = n; i < SERIAL_MAX_TOKENS; ++i) tok[i] = nullptr;
  const char* c = tok[0];

  if (!strcmp(c, "help") || !strcmp(c, "?")) printHelp();
  else if (!strcmp(c, "status")) robot_.printStatus();
  else if (!strcmp(c, "pot")) cmdPot(tok, n);
  else if (!strcmp(c, "encoder") || !strcmp(c, "enc")) cmdEncoder();
  else if (!strcmp(c, "servo")) cmdServo(tok, n);
  else if (!strcmp(c, "goto")) cmdGoto(tok, n);
  else if (!strcmp(c, "hold")) cmdHold();
  else if (!strcmp(c, "release")) { robot_.releaseAll(); Serial.println(F("All axes released.")); }
  else if (!strcmp(c, "stepper")) cmdStepper(tok, n);
  else if (!strcmp(c, "record")) robot_.startTeaching();
  else if (!strcmp(c, "stop")) {
    if (robot_.state() == SystemState::TEACHING) robot_.stopTeaching();
    else if (robot_.state() == SystemState::PLAYBACK) robot_.stopPlayback();
    else { robot_.releaseAll(); Serial.println(F("All axes released.")); }
  }
  else if (!strcmp(c, "play")) robot_.startPlayback();
  else if (!strcmp(c, "estop") || !strcmp(c, "#")) robot_.emergencyStop();
  else if (!strcmp(c, "cancel") || !strcmp(c, "*")) robot_.cancel();
  else if (!strcmp(c, "reset")) robot_.resetError();
  else if (!strcmp(c, "mon")) cmdMonitor(tok, n);
  else if (!strcmp(c, "period")) cmdPeriod(tok, n);
  else if (!strcmp(c, "limit")) cmdLimit(tok, n);
  else if (!strcmp(c, "sd")) cmdSd();
  else if (!strcmp(c, "ls")) robot_.sd_.list(Serial);
  else if (!strcmp(c, "media") || !strcmp(c, "medium")) {
    if (n < 2) robot_.printMedium();
    else if (!strcmp(tok[1], "sd")) robot_.selectMedium(Medium::SD_CARD);
    else if (!strcmp(tok[1], "eeprom") || !strcmp(tok[1], "arduino")) robot_.selectMedium(Medium::EEPROM_INTERNAL);
    else err(F("media [sd|eeprom]"));
  }
  else if (!strcmp(c, "cal") || !strcmp(c, "calibrate")) cmdCal(tok, n);
  else err(F("unknown command - type 'help'"));
}

// -----------------------------------------------------------------------------
void SerialConsole::cmdPot(char** t, uint8_t n) {
  uint8_t i;
  if (n < 2 || !parseJoint(t[1], NUM_SERVO_JOINTS, i)) return;
  PositionSensor& p = robot_.pots_[i];
  const PositionSensorConfig& c = robot_.cal_.data.pot[i];
  Serial.print(F("POT")); Serial.print(i + 1);
  Serial.print(F(": raw ")); Serial.print(p.raw());
  Serial.print(F(", filtered ")); Serial.print(p.filteredRaw(), 1);
  Serial.print(F(", angle ")); Serial.print(p.angle(), 2);
  Serial.print(F(" deg, ")); Serial.print(p.isValid() ? F("VALID") : F("INVALID"));
  Serial.print(F(" (last issue: ")); Serial.print(potIssueName(p.lastIssue())); Serial.println(F(")"));
  Serial.print(F("  cal: raw ")); Serial.print(c.rawMin); Serial.print(F("..")); Serial.print(c.rawMax);
  Serial.print(F(" -> ")); Serial.print(c.angleMin, 2); Serial.print(F("..")); Serial.print(c.angleMax, 2);
  Serial.print(F(" deg, offset ")); Serial.print(c.offset, 2);
  Serial.print(F(", inverted ")); Serial.print(c.inverted);
  Serial.println((robot_.cal_.data.flags & CAL_POT(i)) ? F(" [calibrated]") : F(" [NOT calibrated]"));
  // Noise statistics since the previous "pot n" (or boot): shows contact noise
  // or interference from the servo supply that a single reading hides.
  Serial.print(F("  since last check: ")); Serial.print(p.sampleCount());
  Serial.print(F(" readings, raw ")); Serial.print(p.seenMin()); Serial.print(F(".."));
  Serial.print(p.seenMax()); Serial.print(F(", rejected: jump ")); Serial.print(p.jumpCount());
  Serial.print(F(", range ")); Serial.print(p.rangeCount());
  Serial.print(F(", rail ")); Serial.println(p.railCount());
  if (p.jumpCount() > 0)
    Serial.println(F("  -> noise spikes: check the pot's GND/5V/wiper contacts; servo supply GND to Mega GND at one point; 100 nF wiper-GND"));
  if (p.rangeCount() > 0) {
    Serial.print(F("  -> raw ")); Serial.print(p.raw()); Serial.print(F(" would be "));
    Serial.print(p.rawToAngle(p.raw()), 1); Serial.print(F(" deg with this calibration ("));
    Serial.print(c.inverted ? c.angleMax : c.angleMin, 1); Serial.print(F(" deg at raw "));
    Serial.print(c.rawMin); Serial.print(F(", ")); Serial.print(c.inverted ? c.angleMin : c.angleMax, 1);
    Serial.print(F(" deg at raw ")); Serial.print(c.rawMax); Serial.println(F(")."));
    Serial.println(F("     If the joint is not really there, the calibration is wrong or the pot slipped on"));
    Serial.println(F("     its shaft: redo 'cal pot' lo/hi at the real ends of the joint (watch 'mon raw')."));
  }
  p.clearStats();
}

void SerialConsole::cmdEncoder() {
  AS5600Encoder& e = robot_.enc_;
  const int16_t raw = e.readRawAngle();
  if (raw < 0) {
    Serial.print(F("AS5600: NOT RESPONDING on I2C (address 0x36). I2C errors "));
    Serial.println(e.errorCount());
    Serial.println(F("  Check SDA=D20, SCL=D21, VCC and GND of the module; run T03 for an I2C scan."));
    return;
  }
  Serial.print(F("AS5600: raw ")); Serial.print(raw);
  Serial.print(F(", single-turn ")); Serial.print(e.readDegrees(), 2);
  Serial.print(F(" deg, joint ")); Serial.print(e.getFilteredAngle(), 2);
  Serial.print(F(" deg, ")); Serial.println(e.isValid() ? F("VALID") : F("INVALID"));
  Serial.print(F("  status 0x")); Serial.print(e.status(), HEX);
  Serial.print(F(" MD=")); Serial.print((e.status() & AS5600Encoder::STATUS_MD) ? 1 : 0);
  Serial.print(F(" ML=")); Serial.print((e.status() & AS5600Encoder::STATUS_ML) ? 1 : 0);
  Serial.print(F(" MH=")); Serial.print((e.status() & AS5600Encoder::STATUS_MH) ? 1 : 0);
  Serial.print(F(" AGC=")); Serial.print(e.agc());
  Serial.print(F(", zero ")); Serial.print(e.getZeroOffset());
  Serial.print(F(", dir ")); Serial.print(e.getDirection() ? 1 : 0);
  Serial.print(F(", I2C errors ")); Serial.print(e.errorCount());
  Serial.print(F(", last issue: ")); Serial.println(encIssueName(e.lastIssue()));
}

void SerialConsole::cmdServo(char** t, uint8_t n) {
  uint8_t i;
  if (n < 3 || !parseJoint(t[1], NUM_SERVO_JOINTS, i)) { if (n < 3) err(F("servo <1-4> <us>|stop")); return; }
  if (!strcmp(t[2], "stop")) { robot_.servos_[i].stop(); Serial.println(F("Servo stopped.")); return; }
  if (robot_.state() != SystemState::IDLE) { err(F("only allowed in IDLE")); return; }
  long us;
  if (!parsePulse(t[2], us)) {
    err(F("give 0..180 (same as myservo.write) or 544..2400 us"));
    return;
  }
  if (robot_.servos_[i].isClosedLoop()) { err(F("axis is in closed loop - 'release' first")); return; }
  if (!robot_.servos_[i].setRawPWM((uint16_t)us)) { err(F("pot sensor invalid - refused")); return; }
  Serial.print(F("Servo ")); Serial.print(i + 1); Serial.print(F(" OPEN LOOP ")); printPulse((uint16_t)us);
  Serial.print(F(", stop = ")); printPulse(robot_.cal_.data.servo[i].stopPWM);
  Serial.println(F("; limit-guarded, auto-stop after 10 s."));
}

void SerialConsole::cmdGoto(char** t, uint8_t n) {
  uint8_t j;
  float deg;
  if (n < 3) { err(F("goto <1-5> <deg>")); return; }
  if (!parseJoint(t[1], NUM_JOINTS, j)) return;
  if (!toFloat(t[2], deg)) { err(F("bad angle")); return; }
  if (robot_.state() != SystemState::IDLE || robot_.calibrating()) { err(F("only allowed in IDLE")); return; }
  const uint16_t need = j < NUM_SERVO_JOINTS ? (CAL_POT(j) | CAL_SERVO(j) | CAL_LIMIT(j))
                                             : (CAL_ENC_ZERO | CAL_STEPPER | CAL_LIMIT(j));
  if ((robot_.cal_.data.flags & need) != need) { err(F("joint not calibrated (pot/neutral/limits)")); return; }
  if (deg < robot_.jointMin(j) || deg > robot_.jointMax(j)) Serial.println(F("Target clamped to joint limits."));
  bool ok;
  if (j < NUM_SERVO_JOINTS) {
    ok = robot_.servos_[j].enableClosedLoop();
    if (ok) robot_.servos_[j].setTarget(deg);
  } else {
    ok = robot_.base_.enableClosedLoop();
    if (ok) robot_.base_.setTarget(deg);
  }
  if (!ok) { err(F("cannot enable: sensor invalid or joint outside limits")); return; }
  Serial.print(F("Joint ")); Serial.print(j + 1); Serial.print(F(" closed loop -> "));
  Serial.print(j < NUM_SERVO_JOINTS ? robot_.servos_[j].requestedTarget() : robot_.base_.requestedTarget(), 2);
  Serial.println(F(" deg (holds until 'release', * or #)"));
}

void SerialConsole::cmdHold() {
  if (robot_.state() != SystemState::IDLE || robot_.calibrating()) { err(F("only allowed in IDLE")); return; }
  if (!robot_.checkCalibration(true)) { err(F("robot not fully calibrated")); return; }
  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) {
    if (!robot_.servos_[i].enableClosedLoop()) { robot_.releaseAll(); err(F("a servo joint cannot be enabled")); return; }
  }
  if (!robot_.base_.enableClosedLoop()) { robot_.releaseAll(); err(F("base cannot be enabled")); return; }
  Serial.println(F("Holding all joints at their current position."));
}

void SerialConsole::cmdStepper(char** t, uint8_t n) {
  if (n < 2) { err(F("stepper <steps>|off")); return; }
  if (!strcmp(t[1], "off")) { robot_.base_.disable(); Serial.println(F("Stepper disabled.")); return; }
  if (!requireQuiet()) return;
  long steps;
  if (!toLong(t[1], steps) || steps == 0) { err(F("bad step count")); return; }
  const uint16_t need = CAL_ENC_ZERO | CAL_LIMIT(BASE_JOINT);
  const bool limitsKnown = (robot_.cal_.data.flags & need) == need && robot_.enc_.isValid();
  if (!limitsKnown) {
    const long cap = (long)(robot_.base_.stepsPerDegree() * 90.0f);
    if (labs(steps) > cap) {
      steps = steps > 0 ? cap : -cap;
      Serial.print(F("Base limits unknown: move capped to +-90 deg = ")); Serial.print(cap); Serial.println(F(" steps."));
    }
  }
  if (!robot_.base_.startTestMove(steps, limitsKnown)) { err(F("base busy")); return; }
  Serial.print(F("Stepper test move ")); Serial.print(steps); Serial.println(F(" steps (open loop, # to stop)."));
}

void SerialConsole::cmdMonitor(char** t, uint8_t n) {
  uint8_t a = 1;
  robot_.monitorRaw_ = false;
  if (n >= 2 && !strcmp(t[1], "raw")) { robot_.monitorRaw_ = true; a = 2; }
  if (n <= a) { robot_.monitorPeriodMs_ = 100; }
  else if (!strcmp(t[a], "off")) { robot_.monitorPeriodMs_ = 0; Serial.println(F("Monitor off.")); return; }
  else {
    long ms;
    if (!toLong(t[a], ms) || ms < 20 || ms > 5000) { err(F("mon [raw] <20..5000 ms>|off")); return; }
    robot_.monitorPeriodMs_ = (uint16_t)ms;
  }
  Serial.print(F("Monitor every ")); Serial.print(robot_.monitorPeriodMs_);
  Serial.print(robot_.monitorRaw_ ? F(" ms, raw pot counts R1..R4") : F(" ms"));
  Serial.println(F(" ('mon off' to stop)."));
}

void SerialConsole::cmdPeriod(char** t, uint8_t n) {
  if (n >= 2) {
    if (!requireQuiet()) return;
    long ms;
    if (!toLong(t[1], ms) || ms < MIN_SAMPLE_PERIOD_MS || ms > MAX_SAMPLE_PERIOD_MS) {
      Serial.print(F("ERR: period must be ")); Serial.print(MIN_SAMPLE_PERIOD_MS);
      Serial.print(F("..")); Serial.println(MAX_SAMPLE_PERIOD_MS);
      return;
    }
    robot_.cal_.data.samplePeriodMs = (uint16_t)ms;
  }
  Serial.print(F("Teaching sample period: ")); Serial.print(robot_.cal_.data.samplePeriodMs);
  Serial.println(F(" ms ('cal save' to make it permanent)."));
}

void SerialConsole::cmdLimit(char** t, uint8_t n) {
  uint8_t j;
  float lo, hi;
  if (n < 4) { err(F("limit <1-5> <min> <max>")); return; }
  if (!parseJoint(t[1], NUM_JOINTS, j) || !requireQuiet()) return;
  if (!toFloat(t[2], lo) || !toFloat(t[3], hi) || lo >= hi) { err(F("need min < max")); return; }
  if (j < NUM_SERVO_JOINTS) {
    const PositionSensorConfig& p = robot_.cal_.data.pot[j];
    if (robot_.cal_.data.flags & CAL_POT(j)) {
      const float sMin = min(p.angleMin, p.angleMax) + p.offset;
      const float sMax = max(p.angleMin, p.angleMax) + p.offset;
      if (lo < sMin || hi > sMax) {
        Serial.print(F("ERR: limits must lie inside the pot's calibrated range "));
        Serial.print(sMin, 1); Serial.print(F("..")); Serial.println(sMax, 1);
        return;
      }
    } else {
      Serial.println(F("WARNING: pot not calibrated yet; re-check limits after calibration."));
    }
    robot_.cal_.data.servo[j].minAngle = lo;
    robot_.cal_.data.servo[j].maxAngle = hi;
  } else {
    if (lo <= -179.0f || hi >= 179.0f) { err(F("base limits must lie inside (-179, 179) deg of AS5600 zero")); return; }
    robot_.cal_.data.stepper.minAngle = lo;
    robot_.cal_.data.stepper.maxAngle = hi;
  }
  robot_.cal_.data.flags |= CAL_LIMIT(j);
  Serial.print(F("Joint ")); Serial.print(j + 1); Serial.print(F(" limits ")); Serial.print(lo, 2);
  Serial.print(F("..")); Serial.print(hi, 2); Serial.println(F(" deg ('cal save' to store)."));
}

void SerialConsole::cmdSd() {
  if (robot_.state() != SystemState::IDLE) { err(F("only allowed in IDLE")); return; }
  Serial.println(F("Re-initialising SD..."));
  if (!robot_.sd_.reinit()) { Serial.println(F("SD: NOT AVAILABLE")); return; }
  robot_.sd_.loadLast();
  Serial.print(F("SD: OK, last trajectory: "));
  if (robot_.sd_.hasLast()) { Serial.print('/'); Serial.println(robot_.sd_.lastName()); }
  else Serial.println(F("none"));
}

// -----------------------------------------------------------------------------
// Calibration
// -----------------------------------------------------------------------------
void SerialConsole::cmdCal(char** t, uint8_t n) {
  if (n < 2) { err(F("cal show|save|load|defaults|pot|servo|enc|step")); return; }
  const char* s = t[1];
  if (!strcmp(s, "show")) { printCalibration(); return; }
  if (!requireQuiet()) return;
  if (!strcmp(s, "save")) {
    robot_.cal_.save();
    Serial.println(F("Calibration saved to EEPROM."));
  } else if (!strcmp(s, "load")) {
    Serial.println(robot_.cal_.load() ? F("Calibration loaded from EEPROM.") : F("EEPROM invalid - defaults loaded."));
    robot_.applyCalibration();
  } else if (!strcmp(s, "defaults")) {
    robot_.cal_.setDefaults();
    robot_.applyCalibration();
    Serial.println(F("Defaults loaded (NOT calibrated, not saved - 'cal save' to overwrite EEPROM)."));
  } else if (!strcmp(s, "pot")) calPot(t, n);
  else if (!strcmp(s, "servo")) calServo(t, n);
  else if (!strcmp(s, "enc")) calEncoder(t, n);
  else if (!strcmp(s, "step")) calStepper(t, n);
  else err(F("unknown cal command"));
}

void SerialConsole::calPot(char** t, uint8_t n) {
  uint8_t i;
  float deg;
  if (n < 5) { err(F("cal pot <n> lo|hi|offset <deg>")); return; }
  if (!parseJoint(t[2], NUM_SERVO_JOINTS, i)) return;
  if (!toFloat(t[4], deg)) { err(F("bad angle")); return; }
  PositionSensorConfig& c = robot_.cal_.data.pot[i];

  if (!strcmp(t[3], "offset")) {
    c.offset = deg;
    robot_.pots_[i].reset();
    Serial.print(F("POT")); Serial.print(i + 1); Serial.print(F(" offset = ")); Serial.println(deg, 2);
    return;
  }
  uint8_t k;
  if (!strcmp(t[3], "lo")) k = 0;
  else if (!strcmp(t[3], "hi")) k = 1;
  else { err(F("use lo, hi or offset")); return; }

  // 64 readings over ~30 ms (more than one 20 ms servo frame): mean + noise.
  int16_t mn, mx;
  const uint16_t raw = robot_.pots_[i].averageRaw(64, 400, &mn, &mx);
  potCalRaw_[i][k] = raw;
  potCalNoise_[i][k] = (uint8_t)min((mx - mn + 1) / 2, 255);
  potCalAngle_[i][k] = deg;
  potCalHave_[i] |= (uint8_t)(1 << k);
  Serial.print(F("POT")); Serial.print(i + 1); Serial.print(k ? F(" hi: raw ") : F(" lo: raw "));
  Serial.print(raw); Serial.print(F(" (readings ")); Serial.print(mn); Serial.print(F(".."));
  Serial.print(mx); Serial.print(F(") = ")); Serial.print(deg, 2); Serial.println(F(" deg"));
  if (potCalHave_[i] != 3) { Serial.println(F("Now move the joint to the other point and set it.")); return; }

  const uint16_t rLo = potCalRaw_[i][0], rHi = potCalRaw_[i][1];
  const float aLo = potCalAngle_[i][0], aHi = potCalAngle_[i][1];
  potCalHave_[i] = 0;
  if (aLo >= aHi) { err(F("lo angle must be smaller than hi angle - repeat")); return; }
  if (abs((int16_t)rHi - (int16_t)rLo) < 50) { err(F("raw span < 50 counts - use points further apart")); return; }
  if (rLo < rHi) { c.rawMin = rLo; c.rawMax = rHi; c.inverted = 0; }
  else           { c.rawMin = rHi; c.rawMax = rLo; c.inverted = 1; }
  c.angleMin = aLo;
  c.angleMax = aHi;
  c.offset = 0;
  robot_.cal_.data.flags |= CAL_POT(i);
  robot_.pots_[i].reset();
  Serial.print(F("POT")); Serial.print(i + 1); Serial.print(F(" calibrated: raw "));
  Serial.print(c.rawMin); Serial.print(F("..")); Serial.print(c.rawMax);
  Serial.print(F(", inverted ")); Serial.print(c.inverted);
  Serial.println(F(". Set joint limits next ('limit'), then 'cal save'."));

  // Plausibility: a pot that turns with the joint gives ~3.8 counts per degree
  // (1023 counts / ~270 deg track). Far fewer means the pot barely turned (loose
  // coupling, or the joint was not moved between lo and hi); noise of several
  // degrees makes position control impossible.
  const float countsPerDeg = (float)abs((int16_t)rHi - (int16_t)rLo) / (aHi - aLo);
  const uint8_t noise = max(potCalNoise_[i][0], potCalNoise_[i][1]);
  const float noiseDeg = (float)noise / countsPerDeg;
  Serial.print(F("  resolution ")); Serial.print(countsPerDeg, 2);
  Serial.print(F(" counts/deg, noise +-")); Serial.print(noise);
  Serial.print(F(" counts = +-")); Serial.print(noiseDeg, 1); Serial.println(F(" deg"));
  if (countsPerDeg < POT_MIN_COUNTS_PER_DEG) {
    Serial.println(F("WARNING: the pot hardly turned between lo and hi (a pot turning with the joint"));
    Serial.println(F("  gives ~3.8 counts/deg). Check that its shaft is firmly coupled to the joint (set"));
    Serial.println(F("  screw, coupling) and that the joint was really moved to the other end before 'hi'."));
    Serial.println(F("  Watch 'mon raw' while moving the joint by hand from end to end."));
  }
  if (noiseDeg > POT_MAX_NOISE_DEG) {
    Serial.println(F("WARNING: pot noise is larger than the servo deadband - the joint will jitter."));
    Serial.println(F("  Check the pot's GND/5V/wiper contacts, join servo supply GND and Mega GND at one"));
    Serial.println(F("  point, add 100 nF from the wiper to GND."));
  }
  if (c.rawMin <= POT_RAIL_LOW + POT_RAIL_CAL_TOL || c.rawMax >= POT_RAIL_HIGH - POT_RAIL_CAL_TOL) {
    Serial.println(F("NOTE: a calibration point is at the end of the pot track (raw 0/1023)."));
    Serial.println(F("  That end is accepted as a joint position. A broken pot GND/5V wire there looks"));
    Serial.println(F("  like 'joint at its end' and is only caught by the stall/following watchdogs."));
    Serial.println(F("  Set the limit on that side a few degrees inside the calibration point."));
  }
}

void SerialConsole::calServo(char** t, uint8_t n) {
  uint8_t i;
  if (n < 3) { err(F("cal servo <n> [auto|stop|range|dir|kp|db|effort|up|down|speed|ff|brake] ...")); return; }
  if (!parseJoint(t[2], NUM_SERVO_JOINTS, i)) return;
  ServoConfig& c = robot_.cal_.data.servo[i];
  const char* what = n >= 4 ? t[3] : "auto";

  if (!strcmp(what, "auto")) {
    if (!(robot_.cal_.data.flags & CAL_POT(i))) { err(F("calibrate the pot of this joint first")); return; }
    if (!robot_.servoCal_.start(i, &robot_.servos_[i], &robot_.pots_[i], &c))
      err(F("cannot start: pot invalid or joint within 3 deg of a limit - move it to mid-range"));
    return;
  }
  if (!strcmp(what, "range")) {
    long lo, hi;
    if (n < 6 || !parsePulse(t[4], lo) || !parsePulse(t[5], hi)) {
      err(F("cal servo <n> range <min> <max>  (0..180 write-angle or 544..2400 us)")); return;
    }
    if (lo >= (long)c.stopPWM || hi <= (long)c.stopPWM) { err(F("need min < stop < max")); return; }
    c.minPWM = (uint16_t)lo;
    c.maxPWM = (uint16_t)hi;
  } else {
    float v;
    if (n < 5 || !toFloat(t[4], v)) { err(F("missing value")); return; }
    if (!strcmp(what, "stop")) {
      long us;
      if (!parsePulse(t[4], us)) { err(F("stop: 0..180 (write-angle, e.g. 90) or 544..2400 us")); return; }
      // Keep the speed range centred on the new neutral point.
      const int16_t half = max((int16_t)c.maxPWM - (int16_t)c.stopPWM, (int16_t)c.stopPWM - (int16_t)c.minPWM);
      c.stopPWM = (uint16_t)us;
      c.minPWM = (uint16_t)max((long)SERVO_PWM_ABS_MIN, us - half);
      c.maxPWM = (uint16_t)min((long)SERVO_PWM_ABS_MAX, us + half);
      robot_.cal_.data.flags |= CAL_SERVO(i);
    } else if (!strcmp(what, "dir")) c.inverted = v != 0 ? 1 : 0;
    else if (!strcmp(what, "kp")) { if (v <= 0 || v > 50) { err(F("kp 0..50 us/deg")); return; } c.kp = v; }
    else if (!strcmp(what, "db")) { if (v < 0.2f || v > 10) { err(F("deadband 0.2..10 deg")); return; } c.deadband = v; }
    else if (!strcmp(what, "effort")) { if (v < 0 || v > 400) { err(F("effort 0..400 us")); return; } c.effortUp = c.effortDown = (uint16_t)v; }
    else if (!strcmp(what, "up")) { if (v < 0 || v > 400) { err(F("up 0..400 us")); return; } c.effortUp = (uint16_t)v; }
    else if (!strcmp(what, "down")) { if (v < 0 || v > 400) { err(F("down 0..400 us")); return; } c.effortDown = (uint16_t)v; }
    else if (!strcmp(what, "brake")) { if (v < 0 || v > 2) { err(F("brake 0..2 s")); return; } c.brakeS = v; }
    else if (!strcmp(what, "speed")) { if (v < 1 || v > 360) { err(F("speed 1..360 deg/s")); return; } c.maxSpeed = v; }
    else if (!strcmp(what, "ff")) { if (v < 0 || v > 20) { err(F("ff 0..20 us/(deg/s)")); return; } c.ffGain = v; }
    else { err(F("unknown servo parameter")); return; }
  }
  Serial.print(F("Servo ")); Serial.print(i + 1); Serial.print(F(": stop ")); printPulse(c.stopPWM);
  Serial.print(F(" range ")); Serial.print(c.minPWM); Serial.print(F("..")); Serial.print(c.maxPWM);
  Serial.print(F(" inv ")); Serial.print(c.inverted); Serial.print(F(" kp ")); Serial.print(c.kp, 2);
  Serial.print(F(" db ")); Serial.print(c.deadband, 2);
  Serial.print(F(" effort up/down ")); Serial.print(c.effortUp); Serial.print('/'); Serial.print(c.effortDown);
  Serial.print(F(" speed ")); Serial.print(c.maxSpeed, 1);
  Serial.print(F(" ff ")); Serial.print(c.ffGain, 3);
  Serial.print(F(" brake ")); Serial.println(c.brakeS, 2);
}

void SerialConsole::calEncoder(char** t, uint8_t n) {
  if (n < 3) { err(F("cal enc zero|dir <0|1>")); return; }
  AS5600Encoder& e = robot_.enc_;
  if (!strcmp(t[2], "zero")) {
    const int16_t raw = e.readRawAngle();
    if (raw < 0) { err(F("AS5600 not responding")); return; }
    e.setZeroOffset((uint16_t)raw);
    robot_.cal_.data.flags |= CAL_ENC_ZERO;
    Serial.print(F("AS5600 zero offset = ")); Serial.print(raw); Serial.println(F(" (current base position is 0 deg)."));
  } else if (!strcmp(t[2], "dir")) {
    long v;
    if (n < 4 || !toLong(t[3], v)) { err(F("cal enc dir <0|1>")); return; }
    e.setDirection(v != 0);
    Serial.print(F("AS5600 direction inverted = ")); Serial.println(v != 0 ? 1 : 0);
    Serial.println(F("Re-check: turning the base + must increase the angle AND +steps must too ('cal step dir')."));
  } else err(F("cal enc zero|dir <0|1>"));
}

void SerialConsole::calStepper(char** t, uint8_t n) {
  if (n >= 3 && !strcmp(t[2], "auto")) {
    if (!robot_.enc_.isValid()) { err(F("AS5600 invalid - fix it first")); return; }
    const uint16_t need = CAL_ENC_ZERO | CAL_LIMIT(BASE_JOINT);
    if (!robot_.base_.startAutoCal((robot_.cal_.data.flags & need) == need))
      err(F("base too close to a limit (needs 12 deg room) - turn it towards the middle"));
    return;
  }
  float v;
  if (n < 4 || !toFloat(t[3], v)) { err(F("cal step auto | <param> <value>")); return; }
  StepperConfig& c = robot_.cal_.data.stepper;
  const char* what = t[2];
  if (!strcmp(what, "spr")) {
    if (v < 1 || v > 10000) { err(F("spr 1..10000")); return; }
    c.stepsPerRev = (uint16_t)v; stepSprSet_ = true; c.stepsPerDegMeasured = 0;   // manual config wins
  } else if (!strcmp(what, "micro")) {
    const uint8_t m = (uint8_t)v;
    if (v != m || !(m == 1 || m == 2 || m == 4 || m == 8 || m == 16 || m == 32)) { err(F("TB6600 microstepping: 1,2,4,8,16,32")); return; }
    c.microstepping = m; stepMicroSet_ = true; c.stepsPerDegMeasured = 0;
  } else if (!strcmp(what, "gear")) {
    if (v < 0.01f || v > 1000) { err(F("gear 0.01..1000")); return; }
    c.gearRatio = v; c.stepsPerDegMeasured = 0;
  } else if (!strcmp(what, "dir")) c.invertDir = v != 0 ? 1 : 0;
  else if (!strcmp(what, "speed")) { if (v < 1 || v > 360) { err(F("speed 1..360 deg/s")); return; } c.maxSpeed = v; }
  else if (!strcmp(what, "accel")) { if (v < 1 || v > 5000) { err(F("accel 1..5000 deg/s2")); return; } c.accel = v; }
  else if (!strcmp(what, "kp")) { if (v < 0.1f || v > 50) { err(F("kp 0.1..50 1/s")); return; } c.kp = v; }
  else if (!strcmp(what, "db")) { if (v < 0.05f || v > 10) { err(F("deadband 0.05..10 deg")); return; } c.deadband = v; }
  else { err(F("unknown stepper parameter")); return; }

  if (stepSprSet_ && stepMicroSet_) robot_.cal_.data.flags |= CAL_STEPPER;
  robot_.applyCalibration();
  const float spd = robot_.base_.stepsPerDegree();
  Serial.print(F("Stepper: ")); Serial.print(c.stepsPerRev); Serial.print(F(" spr x1/")); Serial.print(c.microstepping);
  Serial.print(F(" x gear ")); Serial.print(c.gearRatio, 3); Serial.print(F(" = ")); Serial.print(spd, 3);
  Serial.print(F(" steps/deg; max ")); Serial.print(c.maxSpeed, 1); Serial.print(F(" deg/s = "));
  Serial.print(c.maxSpeed * spd, 0); Serial.println(F(" steps/s"));
  if (c.maxSpeed * spd > STEPPER_ABS_MAX_SPS) Serial.println(F("WARNING: exceeds 4000 steps/s ceiling, will be capped."));
  if (!(robot_.cal_.data.flags & CAL_STEPPER)) Serial.println(F("Confirm both 'cal step spr' and 'cal step micro' to mark the stepper configured."));
}

void SerialConsole::printCalibration() {
  const CalibrationData& d = robot_.cal_.data;
  Serial.print(F("--- CALIBRATION (flags 0x")); Serial.print(d.flags, HEX);
  Serial.println(robot_.cal_.isComplete() ? F(", complete) ---") : F(", INCOMPLETE) ---"));
  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) {
    const PositionSensorConfig& p = d.pot[i];
    const ServoConfig& s = d.servo[i];
    Serial.print(F("J")); Serial.print(i + 1);
    Serial.print(F(" pot[")); Serial.print((d.flags & CAL_POT(i)) ? 'x' : ' ');
    Serial.print(F("] raw ")); Serial.print(p.rawMin); Serial.print(F("..")); Serial.print(p.rawMax);
    Serial.print(F(" -> ")); Serial.print(p.angleMin, 1); Serial.print(F("..")); Serial.print(p.angleMax, 1);
    Serial.print(F(" off ")); Serial.print(p.offset, 2); Serial.print(F(" inv ")); Serial.println(p.inverted);
    Serial.print(F("   servo[")); Serial.print((d.flags & CAL_SERVO(i)) ? 'x' : ' ');
    Serial.print(F("] stop ")); Serial.print(s.stopPWM); Serial.print(F(" range ")); Serial.print(s.minPWM);
    Serial.print(F("..")); Serial.print(s.maxPWM); Serial.print(F(" inv ")); Serial.print(s.inverted);
    Serial.print(F(" kp ")); Serial.print(s.kp, 2); Serial.print(F(" db ")); Serial.print(s.deadband, 2);
    Serial.print(F(" eff ")); Serial.print(s.effortUp); Serial.print('/'); Serial.print(s.effortDown);
    Serial.print(F(" spd ")); Serial.print(s.maxSpeed, 1);
    Serial.print(F(" ff ")); Serial.println(s.ffGain, 3);
    Serial.print(F("   limits[")); Serial.print((d.flags & CAL_LIMIT(i)) ? 'x' : ' ');
    Serial.print(F("] ")); Serial.print(s.minAngle, 1); Serial.print(F("..")); Serial.println(s.maxAngle, 1);
  }
  const StepperConfig& st = d.stepper;
  Serial.print(F("J5 enc[")); Serial.print((d.flags & CAL_ENC_ZERO) ? 'x' : ' ');
  Serial.print(F("] zero ")); Serial.print(d.enc.zeroOffset); Serial.print(F(" inv ")); Serial.println(d.enc.inverted);
  Serial.print(F("   stepper[")); Serial.print((d.flags & CAL_STEPPER) ? 'x' : ' ');
  Serial.print(F("] spr ")); Serial.print(st.stepsPerRev); Serial.print(F(" micro ")); Serial.print(st.microstepping);
  Serial.print(F(" gear ")); Serial.print(st.gearRatio, 3); Serial.print(F(" dirInv ")); Serial.print(st.invertDir);
  Serial.print(F(" spd ")); Serial.print(st.maxSpeed, 1); Serial.print(F(" acc ")); Serial.print(st.accel, 1);
  Serial.print(F(" kp ")); Serial.print(st.kp, 2); Serial.print(F(" db ")); Serial.println(st.deadband, 2);
  Serial.print(F("   limits[")); Serial.print((d.flags & CAL_LIMIT(BASE_JOINT)) ? 'x' : ' ');
  Serial.print(F("] ")); Serial.print(st.minAngle, 1); Serial.print(F("..")); Serial.println(st.maxAngle, 1);
  Serial.print(F("Sample period ")); Serial.print(d.samplePeriodMs); Serial.println(F(" ms"));
}
