// Hardware-in-the-loop style simulation of the 5-axis firmware on the host.
// The REAL firmware sources run unchanged against simulated physics:
//   * 4 continuous-rotation servos: individual neutral offset, dead zone, gain,
//     direction, first-order velocity lag, mechanical end stops
//   * 4 pots with individual (some inverted) raw mappings + noise
//   * NEMA17 driven by the firmware's own Timer3 ISR pulses (DIR polarity reversed)
//   * AS5600 with magnet mount offset, reversed direction, noise
//   * SD card with block latency and random 60 ms busy spikes
// Scenario = the DESIGN.md testing procedure, with PASS/FAIL checks.
#include "Arduino.h"
#include "Servo.h"
#include "SD.h"
#include "EEPROM.h"
#define private public   // test access to internals (host build only)
#include "RobotController.h"
#undef private

int __heap_start;
int* __brkval = nullptr;

extern std::vector<std::pair<uint64_t, std::string>> g_serialLines;
extern bool g_echo;
extern std::deque<char> g_keyQueue;
extern uint64_t g_isrCount;
void sim_hw_reset();

#include "sim_plant.h"
void TIMER3_CAPT_vect(void); // firmware step ISR

// =============================================================================
// Harness
// =============================================================================
static RobotController* R = nullptr;
static std::function<void()> g_script;
static int g_pass = 0, g_fail = 0;

#define CHECK(cond, ...)                                             \
  do {                                                               \
    char _m[256];                                                    \
    snprintf(_m, sizeof(_m), __VA_ARGS__);                           \
    if (cond) { g_pass++; printf("  PASS  %s\n", _m); }              \
    else { g_fail++; printf("  FAIL  %s\n", _m); }                   \
  } while (0)


static void pass() {
  sim_consume(15);
  R->updateKeypad();
  R->updateConsole();
  R->updatePositionSensors();
  R->updateEncoder();
  R->updateSafety();
  R->updateTeaching();
  R->updatePlayback();
  R->updateCalibration();
  R->updateServoControllers();
  R->updateStepperController();
  R->updateDiagnostics();
}
static void runMs(double ms) {
  const uint64_t end = g_simUs + (uint64_t)(ms * 1000);
  while (g_simUs < end) {
    if (g_script) g_script();
    pass();
  }
}
static size_t mark() { return g_serialLines.size(); }
static const std::string* findLine(const char* s, size_t from) {
  for (size_t i = from; i < g_serialLines.size(); ++i)
    if (g_serialLines[i].second.find(s) != std::string::npos) return &g_serialLines[i].second;
  return nullptr;
}
static uint64_t lineTime(const char* s, size_t from) {
  for (size_t i = from; i < g_serialLines.size(); ++i)
    if (g_serialLines[i].second.find(s) != std::string::npos) return g_serialLines[i].first;
  return 0;
}
static bool runUntil(const char* s, size_t from, double timeoutMs) {
  const uint64_t end = g_simUs + (uint64_t)(timeoutMs * 1000);
  while (g_simUs < end) {
    if (findLine(s, from)) return true;
    if (g_script) g_script();
    pass();
  }
  return findLine(s, from) != nullptr;
}
static void cmd(const std::string& c) {
  for (char ch : c) Serial.in.push_back(ch);
  Serial.in.push_back('\n');
  runMs(40);
}
static void key(char k) {
  g_keyQueue.push_back(k);
  runMs(5);
}
static void dumpSince(size_t from, size_t maxLines = 40) {
  for (size_t i = from; i < g_serialLines.size() && i < from + maxLines; ++i)
    printf("      | %s\n", g_serialLines[i].second.c_str());
}
static void reboot() {
  sim_hw_reset();
  pinMode(PIN_ENABLE, OUTPUT);   // setup()
  digitalWrite(PIN_ENABLE, HIGH);
  R = new RobotController();
  R->begin();
}
static bool driverEnabled() { return sim_driver_enabled(); }
static_assert(PIN_STEP == SIM_PIN_STEP && PIN_DIR == SIM_PIN_DIR && PIN_ENABLE == SIM_PIN_ENA,
              "simulator stepper pins differ from Config.h");
static bool anyServoAttached() {
  for (auto& p : sp) if (g_servoAttached[p.pin]) return true;
  return false;
}

// Operator's hand motion used for teaching (and as the playback reference).
static const double A[4] = {30, 25, 35, 28}, T[4] = {8, 7, 9, 10};
static double humanServo(int i, double t) { return 135 + A[i] * sin(2 * M_PI * t / T[i]); }
static double humanBase(double t) { return 40 * sin(2 * M_PI * t / 10); }

// =============================================================================
// Tests
// =============================================================================
static void testCsvUnits() {
  printf("\n[0] TrajectoryCsv unit tests\n");
  TrajSample s;
  TrajCsv::LineInfo info;
  CHECK(TrajCsv::parseLine("20,91.00,45.40,120.80,88.90,-11.10", s, info) == TrajCsv::LT_SAMPLE &&
            s.t == 20 && fabs(s.q[4] + 11.1f) < 1e-4, "valid sample parsed");
  CHECK(TrajCsv::parseLine("#ROBOT5,1,20", s, info) == TrajCsv::LT_HEADER && info.headerPeriod == 20, "header parsed");
  CHECK(TrajCsv::parseLine("#END,500,9980", s, info) == TrajCsv::LT_FOOTER && info.footerSamples == 500, "footer parsed");
  CHECK(TrajCsv::parseLine("20,91,45,120,88", s, info) == TrajCsv::LT_MALFORMED, "missing field rejected");
  CHECK(TrajCsv::parseLine("20,91,45,120,88,1,2", s, info) == TrajCsv::LT_MALFORMED, "extra field rejected");
  CHECK(TrajCsv::parseLine("20,nan,45,120,88,1", s, info) == TrajCsv::LT_MALFORMED, "NaN rejected");
  CHECK(TrajCsv::parseLine("abc", s, info) == TrajCsv::LT_MALFORMED, "garbage rejected");
  CHECK(TrajCsv::parseLine("-5,1,2,3,4,5", s, info) == TrajCsv::LT_MALFORMED, "negative time rejected");
  CHECK(TrajCsv::parseLine("20,1,2,3,4,5000", s, info) == TrajCsv::LT_MALFORMED, "absurd angle rejected");
  CHECK(TrajCsv::parseLine("20,1,2,3,4,5x", s, info) == TrajCsv::LT_MALFORMED, "trailing junk rejected");
  s.t = 123456;
  for (int j = 0; j < 5; ++j) s.q[j] = -123.456f + j;
  char buf[TRAJ_LINE_MAX];
  const uint8_t n = TrajCsv::formatSample(buf, sizeof(buf), s);
  TrajSample r;
  buf[n - 1] = 0;
  CHECK(n > 0 && TrajCsv::parseLine(buf, r, info) == TrajCsv::LT_SAMPLE && r.t == s.t && fabs(r.q[0] - s.q[0]) < 0.006,
        "format/parse round trip (%s)", buf);
  char tiny[10];
  CHECK(TrajCsv::formatSample(tiny, sizeof(tiny), s) == 0, "format overflow detected, no buffer overrun");
}

static void testBoot() {
  printf("\n[1] Startup\n");
  const size_t m = mark();
  reboot();
  CHECK(findLine("=== 5-AXIS ROBOT CONTROLLER ===", m), "banner");
  CHECK(findLine("defaults loaded", m), "blank EEPROM -> defaults, reported NOT calibrated");
  CHECK(findLine("SD: OK", m), "SD OK");
  CHECK(SD.lastClockHz == 1000000UL, "SD data clock %lu Hz (conservative 1 MHz)", (unsigned long)SD.lastClockHz);
  CHECK(findLine("AS5600: OK", m), "AS5600 OK");
  for (int i = 1; i <= 4; ++i) {
    char s[16]; snprintf(s, sizeof(s), "POT%d: OK", i);
    CHECK(findLine(s, m), "%s", s);
  }
  CHECK(findLine("System state: IDLE", m), "state IDLE");
  CHECK(!driverEnabled() && !anyServoAttached(), "actuators off after boot");
  const size_t m2 = mark();
  key('3');
  runMs(50);
  CHECK(findLine("Playback refused", m2) && R->state() == SystemState::IDLE, "playback refused when uncalibrated / no trajectory");
}

static void testPots() {
  printf("\n[2] Potentiometer calibration (two-point, individual mappings)\n");
  for (int i = 0; i < 4; ++i) {
    char c[48];
    sp[i].theta = 30; runMs(50);
    snprintf(c, sizeof(c), "cal pot %d lo 30", i + 1); cmd(c);
    sp[i].theta = 240; runMs(50);
    snprintf(c, sizeof(c), "cal pot %d hi 240", i + 1); cmd(c);
    double maxErr = 0;
    for (double a : {45.0, 100.0, 180.0, 225.0}) {
      sp[i].theta = a;
      runMs(60);
      maxErr = (std::max)(maxErr, fabs(R->jointAngle(i) - a));
    }
    CHECK(maxErr < 0.6, "POT%d angle error %.2f deg (inverted=%d)", i + 1, maxErr, R->cal_.data.pot[i].inverted);
    if (i == 0) {
      const size_t mc = g_serialLines.size() >= 8 ? g_serialLines.size() - 8 : 0;
      const std::string* res = findLine("resolution", mc);
      CHECK(res && !findLine("WARNING", mc), "good pot: no warning,%s", res ? res->c_str() + 1 : " (no resolution line)");
    }
    snprintf(c, sizeof(c), "limit %d 40 230", i + 1); cmd(c);
    sp[i].theta = 135;
  }
  runMs(100);
  const size_t m = mark();
  cmd("limit 1 -10 230");
  CHECK(findLine("must lie inside", m) != nullptr, "limit outside pot range rejected");
}

// Breakaway efforts in pulse space: above / below the still pulse.
static void pwmEfforts(const ServoConfig& c, int& above, int& below) {
  above = c.inverted ? c.effortDown : c.effortUp;
  below = c.inverted ? c.effortUp : c.effortDown;
}

static void testServoNeutral() {
  printf("\n[3] Servo calibration (cal servo N)\n");
  for (int i = 0; i < 4; ++i) {
    sp[i].theta = 135;
    const size_t m = mark();
    char c[32]; snprintf(c, sizeof(c), "cal servo %d", i + 1); cmd(c);
    const bool ok = runUntil("stopPWM=", m, 90000);
    const ServoConfig& sc = R->cal_.data.servo[i];
    int above, below;
    pwmEfforts(sc, above, below);
    const int edgeHi = sp[i].trueStop + sp[i].dz, edgeLo = sp[i].trueStop - sp[i].dz;
    CHECK(ok && (int)sc.stopPWM >= edgeLo - 1 && (int)sc.stopPWM <= edgeHi + 1,
          "servo %d still pulse %u inside its real still band %d..%d", i + 1, sc.stopPWM, edgeLo, edgeHi);
    CHECK(sc.inverted == (sp[i].sign < 0 ? 1 : 0), "servo %d direction detected (inverted=%d)", i + 1, sc.inverted);
    CHECK((int)sc.stopPWM + above >= edgeHi - 1 && (int)sc.stopPWM + above <= edgeHi + 20 &&
          (int)sc.stopPWM - below <= edgeLo + 1 && (int)sc.stopPWM - below >= edgeLo - 20,
          "servo %d breakaway: moves above %d / below %d us (real edges %d / %d)",
          i + 1, sc.stopPWM + above, sc.stopPWM - below, edgeHi, edgeLo);
    CHECK(fabs(sc.ffGain - 1.0 / sp[i].gain) < 0.35 / sp[i].gain, "servo %d ffGain %.3f us/(deg/s) (true %.3f)",
          i + 1, sc.ffGain, 1.0 / sp[i].gain);
    CHECK(fabs(sp[i].theta - 135) < 30, "servo %d calibration travel small (ended at %.1f deg)", i + 1, sp[i].theta);
    runMs(200);
    CHECK(!g_servoAttached[sp[i].pin], "servo %d released after calibration", i + 1);
  }
}

// Runs until `s` appears, tracking the travel of servo joint j.
static bool runUntilTrack(const char* s, size_t from, double timeoutMs, int j, double& lo, double& hi) {
  lo = hi = sp[j].theta;
  const uint64_t end = g_simUs + (uint64_t)(timeoutMs * 1000);
  while (g_simUs < end && !findLine(s, from)) {
    pass();
    lo = (std::min)(lo, sp[j].theta);
    hi = (std::max)(hi, sp[j].theta);
  }
  return findLine(s, from) != nullptr;
}

static void testServoCalHard() {
  printf("\n[3b] Servo calibration under hard conditions\n");
  double lo, hi;

  printf("   (a) narrow joint: servo 1 limited to 110..160 deg, stop pulse preset off (1500)\n");
  const ServoConfig saved1 = R->cal_.data.servo[0];
  cmd("limit 1 110 160");
  sp[0].theta = 135; runMs(200);
  R->cal_.data.servo[0].stopPWM = 1500;
  size_t m = mark();
  cmd("cal servo 1");
  bool ok = runUntilTrack("stopPWM=", m, 90000, 0, lo, hi);
  const ServoConfig& c1 = R->cal_.data.servo[0];
  CHECK(ok && abs((int)c1.stopPWM - sp[0].trueStop) <= sp[0].dz + 1 && lo > 113 && hi < 157,
        "50 deg joint: stopPWM %u (still band %d..%d), travel %.1f..%.1f deg inside the 113..157 guard",
        c1.stopPWM, sp[0].trueStop - sp[0].dz, sp[0].trueStop + sp[0].dz, lo, hi);
  CHECK(findLine("  check 1500 us", m) && findLine("  ramp + moves", m) && findLine("  ramp - moves", m),
        "live trace of every step");
  dumpSince(m + 1, 12);
  cmd("limit 1 40 230");
  R->cal_.data.servo[0] = saved1;

  printf("   (b) arm weight on joint 3: lifting needs 170 us more than lowering\n");
  const ServoConfig saved3 = R->cal_.data.servo[2];
  sp[2].loadUs = 170;
  sp[2].theta = 135; runMs(200);
  R->cal_.data.servo[2].stopPWM = 1472;
  m = mark();
  cmd("cal servo 3");
  ok = runUntilTrack("stopPWM=", m, 150000, 2, lo, hi);
  const ServoConfig& c3 = R->cal_.data.servo[2];
  if (ok) printf("      | %s\n", findLine("stopPWM=", m)->c_str());
  const int liftEdge = sp[2].trueStop + sp[2].dz + sp[2].loadUs, lowerEdge = sp[2].trueStop - sp[2].dz;
  CHECK(ok && (int)c3.stopPWM + c3.effortUp >= liftEdge - 1 && (int)c3.stopPWM + c3.effortUp <= liftEdge + 25 &&
        (int)c3.stopPWM - c3.effortDown <= lowerEdge + 1,
        "separate efforts: lift at %d us (real %d), lower at %d us (real %d)",
        c3.stopPWM + c3.effortUp, liftEdge, c3.stopPWM - c3.effortDown, lowerEdge);
  cmd("goto 3 165");
  runMs(5000);
  const double eUp = sp[2].theta - 165;
  cmd("goto 3 115");
  runMs(5000);
  const double eDown = sp[2].theta - 115;
  CHECK(fabs(eUp) <= 2 * c3.deadband && fabs(eDown) <= 2 * c3.deadband,
        "closed loop with the loaded joint: lift to 165 err %.2f, lower to 115 err %.2f", eUp, eDown);
  cmd("release");

  printf("   (b2) same joint with a WRONG stored effort (15 us): the controller adapts by itself\n");
  R->cal_.data.servo[2].effortUp = 15;
  R->cal_.data.servo[2].effortDown = 15;
  sp[2].theta = 135; runMs(300);
  cmd("goto 3 160");
  runMs(6000);
  const double eAdapt = sp[2].theta - 160;
  CHECK(fabs(eAdapt) <= 2 * c3.deadband && R->state() == SystemState::IDLE,
        "stiction boost lifts the joint anyway: err %.2f deg, no fault", eAdapt);
  cmd("release");

  printf("   (c) joint 3 cannot lift at all (blocked upwards)\n");
  sp[2].loadUs = 400;
  sp[2].theta = 135; runMs(200);
  R->cal_.data.servo[2].stopPWM = 1472;
  m = mark();
  cmd("cal servo 3");
  runUntil("FAILED", m, 150000);
  CHECK(findLine("moves only with pulses below", m), "one-sided motion reported (direction blocked / too heavily loaded)");

  printf("   (e) noisy pot on joint 3 (+-5 raw counts, worse than the real robot)\n");
  sp[2].loadUs = 0;
  g_potNoise[2] = 5;
  sp[2].theta = 135; runMs(400);
  R->cal_.data.servo[2].stopPWM = 1472;
  m = mark();
  cmd("cal servo 3");
  ok = runUntil("stopPWM=", m, 150000);
  if (ok) printf("      | %s\n", findLine("stopPWM=", m)->c_str());
  {
    const ServoConfig& c = R->cal_.data.servo[2];
    int above, below;
    pwmEfforts(c, above, below);
    const int edgeHi = sp[2].trueStop + sp[2].dz, edgeLo = sp[2].trueStop - sp[2].dz;
    CHECK(ok && (int)c.stopPWM >= edgeLo - 1 && (int)c.stopPWM <= edgeHi + 1 &&
          (int)c.stopPWM + above >= edgeHi - 1 && (int)c.stopPWM - below <= edgeLo + 1,
          "noise does not fake motion: still %u in %d..%d, edges %d / %d", c.stopPWM, edgeLo, edgeHi,
          c.stopPWM + above, c.stopPWM - below);
  }
  g_potNoise[2] = 1;

  printf("   (f) heavy joint 3: breaks loose only at +170 us, then coasts (the real servo 3)\n");
  sp[2].loadUs = 170; sp[2].stickSlip = true; sp[2].kineticLoadUs = 10; sp[2].tau = 0.5;
  sp[2].theta = 120; runMs(400);
  R->cal_.data.servo[2].stopPWM = 1472;
  m = mark();
  cmd("cal servo 3");
  ok = runUntilTrack("Servo 3: ", m + 2, 200000, 2, lo, hi);
  {
    const std::string* res = findLine("Servo 3: ", m + 2);
    if (res) printf("      | %s\n", res->c_str());
    CHECK(res && res->find("stopPWM=") != std::string::npos && !findLine("same way", m),
          "brakes and waits for the coasting joint, then calibrates (travel %.0f..%.0f deg)", lo, hi);
  }
  sp[2].loadUs = 0; sp[2].stickSlip = false; sp[2].kineticLoadUs = 0; sp[2].tau = 0;
  sp[2].theta = 135; runMs(300);

  printf("   (d) joint 3 does not move at all\n");
  sp[2].blocked = true;
  R->cal_.data.servo[2].stopPWM = 1472;
  m = mark();
  cmd("cal servo 3");
  runUntil("FAILED", m, 150000);
  CHECK(findLine("no motion on POT3", m), "no motion in either direction reported");
  sp[2].blocked = false;
  R->cal_.data.servo[2] = saved3;
  runMs(200);
}

static void testEncoder() {
  printf("\n[4] AS5600 zero / direction / wrap-around\n");
  bp.theta = 0; runMs(100);
  cmd("cal enc zero");
  bp.theta = 10; runMs(100);
  if (R->jointAngle(4) < 0) cmd("cal enc dir 1");
  runMs(200);
  CHECK(fabs(R->jointAngle(4) - 10) < 0.3, "base angle %.2f for true 10.00", R->jointAngle(4));
  double maxErr = 0;
  // Sweep through the raw 4095->0 wrap (at ~108 deg for this magnet mount) and beyond 180.
  for (double a = 10; a <= 200; a += 0.5) { bp.theta = a; runMs(4); maxErr = (std::max)(maxErr, fabs(R->jointAngle(4) - a)); }
  for (double a = 200; a >= -170; a -= 0.5) { bp.theta = a; runMs(4); maxErr = (std::max)(maxErr, fabs(R->jointAngle(4) - a)); }
  CHECK(maxErr < 1.0, "unwrapped angle tracks a -170..200 deg sweep, max error %.2f deg", maxErr);
  for (double a = -170; a <= 0; a += 0.5) { bp.theta = a; runMs(4); }
  runMs(100);
}

static void testStepper() {
  printf("\n[5] Stepper self-calibration (cal step auto) + open-loop test move\n");
  cmd("limit 5 -90 90");
  const double start = bp.theta;
  size_t m = mark();
  cmd("cal step auto");
  runUntil("steps/deg", m, 20000);
  runMs(200);
  const std::string* l = findLine("steps/deg", m);
  float spd = 0;
  if (l) { sscanf(l->c_str(), "Base: %f", &spd); printf("      | %s\n", l->c_str()); }
  CHECK(l && fabs(spd - bp.spdTrue) / bp.spdTrue < 0.03, "measured %.3f steps/deg (true %.3f = 200 x 1/16 x 2:1 belt)",
        spd, bp.spdTrue);
  CHECK(findLine("step direction reversed", m) != nullptr, "reversed DIR wiring detected and corrected");
  {
    extern long g_shortPulses;
    CHECK(g_shortPulses == 0 && bp.steps > 0, "all %ld step pulses long enough for the TB6600 (>= 2.5 us)", (long)bp.steps);
  }
  CHECK(fabs(bp.theta - start) < 0.5 && !driverEnabled(), "base back at its start (%.2f deg off), driver off",
        bp.theta - start);
  m = mark();
  cmd("stepper 400");
  runUntil("Stepper test done", m, 5000);
  l = findLine("Stepper test done", m);
  float cmdDeg = 0, meas = 0;
  if (l) sscanf(l->c_str(), "Stepper test done: %*d steps = %f deg commanded, AS5600 measured %f", &cmdDeg, &meas);
  CHECK(l && fabs(meas - cmdDeg) < 0.5, "test move: commanded %.2f deg, AS5600 %.2f deg", cmdDeg, meas);
  CHECK(!driverEnabled(), "driver disabled after test move");
  cmd("cal save");
  m = mark();
  cmd("status");
  CHECK(findLine("(complete)", m), "calibration complete and saved (EEPROM bytes written: %u)", EEPROM.byteWrites);
  dumpSince(m, 14);
}

static void testClosedLoop() {
  printf("\n[6] Closed-loop step responses (goto)\n");
  for (int i = 0; i < 4; ++i) {
    sp[i].theta = 135; runMs(100);
    char c[32]; snprintf(c, sizeof(c), "goto %d 175", i + 1); cmd(c);
    double peak = 0;
    const uint64_t t0 = g_simUs;
    double tSettle = -1;
    while (g_simUs - t0 < 5000000) {
      runMs(5);
      peak = (std::max)(peak, sp[i].theta);
      if (tSettle < 0 && fabs(sp[i].theta - 175) < 2 * R->cal_.data.servo[i].deadband) tSettle = (g_simUs - t0) / 1e6;
    }
    const double err = sp[i].theta - 175;
    const bool stopped = g_servoPulse[sp[i].pin] == R->cal_.data.servo[i].stopPWM;
    CHECK(fabs(err) <= 2 * R->cal_.data.servo[i].deadband && peak - 175 < 4 && stopped,
          "servo %d: 135->175 settled %.2fs, final err %.2f, overshoot %.2f, output at stopPWM=%d",
          i + 1, tSettle, err, (std::max)(0.0, peak - 175), stopped);
    cmd("release");
  }
  bp.theta = 0; runMs(100);
  cmd("goto 5 45");
  runMs(3500);
  CHECK(fabs(bp.theta - 45) < 1.0, "base: 0->45 final %.2f deg (drift %.2f)", bp.theta, R->base_.driftDeg());
  cmd("goto 5 0");
  runMs(3500);
  CHECK(fabs(bp.theta) < 1.0, "base: 45->0 final %.2f deg", bp.theta);
  cmd("release");
  runMs(100);
  CHECK(!driverEnabled() && !anyServoAttached(), "release de-energises all axes");
}

static void testWriteAngleUnits() {
  printf("\n[6b] Servo pulses in myservo.write() units\n");
  const ServoConfig saved = R->cal_.data.servo[2];
  size_t m = mark();
  cmd("servo 3 100");
  CHECK(g_servoAttached[sp[2].pin] && g_servoPulse[sp[2].pin] == 1575 && findLine("1575 us (write 100.0)", m),
        "'servo 3 100' sends 1575 us = myservo.write(100)");
  cmd("servo 3 stop");
  m = mark();
  cmd("servo 3 80");
  CHECK(g_servoPulse[sp[2].pin] == 1368, "'servo 3 80' sends %d us = myservo.write(80)", g_servoPulse[sp[2].pin]);
  cmd("servo 3 stop");
  cmd("servo 3 1600");
  CHECK(g_servoPulse[sp[2].pin] == 1600, "values above 180 are microseconds");
  cmd("servo 3 stop");
  m = mark();
  cmd("servo 3 300");
  CHECK(findLine("give 0..180", m) != nullptr, "181..543 rejected");
  m = mark();
  cmd("cal servo 3 stop 90");
  CHECK(R->cal_.data.servo[2].stopPWM == 1472 && findLine("stop 1472 us (write 90.0)", m), "'cal servo 3 stop 90' -> 1472 us");
  R->cal_.data.servo[2] = saved;
  runMs(200);
}

static std::string g_lastFile;

static void testTeaching() {
  printf("\n[7] Teaching (hand motion recorded from sensors)\n");
  for (int i = 0; i < 4; ++i) sp[i].theta = 135;
  bp.theta = 0;
  runMs(200);
  size_t m = mark();
  key('1');
  CHECK(findLine("Teaching started: /TRAJ001.CSV", m), "teaching started into /TRAJ001.CSV");
  CHECK(!anyServoAttached() && !driverEnabled(), "all actuators released for hand guiding");
  const uint64_t t0 = g_simUs;
  g_script = [t0]() {
    const double t = (g_simUs - t0) / 1e6;
    for (int i = 0; i < 4; ++i) sp[i].theta = humanServo(i, t);
    bp.theta = humanBase(t);
  };
  runMs(10000);
  m = mark();
  key('2');
  g_script = nullptr;
  CHECK(findLine("Teaching stopped.", m) && findLine("Trajectory saved: /TRAJ001.CSV", m), "saved message");
  dumpSince(m, 4);
  const std::string& f = g_fs.files["TRAJ001.CSV"];
  const size_t lines = std::count(f.begin(), f.end(), '\n');
  CHECK(lines >= 495 && lines <= 506, "file has %zu lines (~500 samples @ 20 ms + header/footer)", lines);
  CHECK(f.rfind("#END,") != std::string::npos, "footer present");
  CHECK(g_fs.files["LAST.TXT"] == "TRAJ001.CSV\n", "LAST.TXT updated");
  // Recorded values vs. the true hand motion.
  double maxErr[5] = {0};
  size_t pos = 0;
  while ((pos = f.find('\n', pos)) != std::string::npos) {
    ++pos;
    TrajSample s; TrajCsv::LineInfo info;
    std::string line = f.substr(pos, f.find('\n', pos) - pos);
    if (TrajCsv::parseLine(line.c_str(), s, info) != TrajCsv::LT_SAMPLE) continue;
    const double t = s.t / 1000.0;
    for (int i = 0; i < 4; ++i) maxErr[i] = (std::max)(maxErr[i], fabs(s.q[i] - humanServo(i, t)));
    maxErr[4] = (std::max)(maxErr[4], fabs(s.q[4] - humanBase(t)));
  }
  CHECK(*std::max_element(maxErr, maxErr + 5) < 1.0,
        "recorded vs true angles: max err J1..J5 = %.2f %.2f %.2f %.2f %.2f deg",
        maxErr[0], maxErr[1], maxErr[2], maxErr[3], maxErr[4]);
  g_lastFile = f;
}

struct TrackStats { double maxErr[5] = {0}, sumSq[5] = {0}, ssMax[5] = {0}; long n = 0; };

static TrackStats playAndTrack(bool expectFinish, double stopAfterS = -1) {
  TrackStats st;
  for (int i = 0; i < 4; ++i) sp[i].theta = 100;   // start far from the trajectory
  bp.theta = -20;
  runMs(200);
  size_t m = mark();
  key('3');
  if (!runUntil("Playback running.", m, 40000)) { dumpSince(m); return st; }
  const uint64_t tRun = lineTime("Playback running.", m);
  const size_t mRun = mark();
  while (!findLine("Playback finished", mRun) && R->state() == SystemState::PLAYBACK) {
    pass();
    const double t = (g_simUs - tRun) / 1e6;
    if (stopAfterS > 0 && t > stopAfterS) break;
    if (t < 0.2 || t > 9.9) continue;
    for (int i = 0; i < 4; ++i) {
      const double e = sp[i].theta - humanServo(i, t);
      st.maxErr[i] = (std::max)(st.maxErr[i], fabs(e)); st.sumSq[i] += e * e;
      if (t > 1.0) st.ssMax[i] = (std::max)(st.ssMax[i], fabs(e));
    }
    const double e = bp.theta - humanBase(t);
    st.maxErr[4] = (std::max)(st.maxErr[4], fabs(e)); st.sumSq[4] += e * e;
    if (t > 1.0) st.ssMax[4] = (std::max)(st.ssMax[4], fabs(e));
    st.n++;
  }
  (void)expectFinish;
  return st;
}

static void testPlayback() {
  printf("\n[8] Playback (closed loop on all 5 axes, streamed from SD)\n");
  const size_t m = mark();
  TrackStats st = playAndTrack(true);
  runUntil("Playback finished", m, 5000);
  CHECK(findLine("Trajectory valid: ", m), "file validated before motion");
  CHECK(findLine("Playback finished", m) && R->state() == SystemState::IDLE, "playback finished -> IDLE");
  printf("      tracking error vs the operator's original motion\n");
  printf("      (the recording starts at full speed, so the first second is an acceleration transient):\n");
  for (int j = 0; j < 5; ++j)
    printf("        J%d  max %.2f  rms %.2f  | after 1 s: max %.2f deg\n", j + 1, st.maxErr[j],
           st.n ? sqrt(st.sumSq[j] / st.n) : 0, st.ssMax[j]);
  double worstServo = 0;
  for (int j = 0; j < 4; ++j) worstServo = (std::max)(worstServo, st.ssMax[j]);
  CHECK(worstServo < 3.0, "servo joints steady tracking error %.2f deg < 3", worstServo);
  CHECK(st.ssMax[4] < 1.5, "base steady tracking error %.2f deg < 1.5 (incl. ~0.4 recording error)", st.ssMax[4]);
  runMs(200);
  CHECK(!anyServoAttached() && !driverEnabled(), "actuators released after playback");
  const size_t ms = mark();
  cmd("status");
  dumpSince(ms + 8, 3);
}

static void testEstop() {
  printf("\n[9] Emergency stop (#) during playback\n");
  playAndTrack(false, 3.0);
  const double before[5] = {sp[0].theta, sp[1].theta, sp[2].theta, sp[3].theta, bp.theta};
  (void)before;
  const uint64_t tKey = g_simUs;
  g_keyQueue.push_back('#');
  uint64_t tStepOff = 0, tServoStop = 0;
  while (g_simUs - tKey < 1000000) {
    pass();
    if (!tStepOff && !driverEnabled()) tStepOff = g_simUs;
    bool allStop = true;
    for (int i = 0; i < 4; ++i)
      if (g_servoAttached[sp[i].pin] && g_servoPulse[sp[i].pin] != R->cal_.data.servo[i].stopPWM) allStop = false;
    if (!tServoStop && allStop) tServoStop = g_simUs;
  }
  CHECK(R->state() == SystemState::IDLE, "state IDLE after #");
  CHECK(tStepOff && (tStepOff - tKey) < 20000, "TB6600 disabled %.1f ms after #", (tStepOff - tKey) / 1000.0);
  CHECK(tServoStop && (tServoStop - tKey) < 20000, "servo outputs at stopPWM %.1f ms after #", (tServoStop - tKey) / 1000.0);
  const double snap[5] = {sp[0].theta, sp[1].theta, sp[2].theta, sp[3].theta, bp.theta};
  runMs(2000);
  double drift = 0;
  for (int i = 0; i < 4; ++i) drift = (std::max)(drift, fabs(sp[i].theta - snap[i]));
  drift = (std::max)(drift, fabs(bp.theta - snap[4]));
  CHECK(drift < 0.5 && !anyServoAttached(), "no motion after stop (max drift %.3f deg over 2 s)", drift);
}

static void testSensorFault() {
  printf("\n[10] Sensor failure during playback\n");
  playAndTrack(false, 2.0);
  size_t m = mark();
  const uint64_t t0 = g_simUs;
  sp[1].potOpen = true;
  runUntil("!!! ERROR", m, 1000);
  const uint64_t tErr = lineTime("!!! ERROR", m);
  CHECK(findLine("potentiometer sensor invalid (joint 2)", m), "pot 2 open wiper -> ERROR (joint 2)");
  CHECK(tErr && tErr - t0 < 120000, "detected after %.1f ms", (tErr - t0) / 1000.0);
  runMs(200);
  CHECK(R->state() == SystemState::ERROR && !anyServoAttached() && !driverEnabled(), "ERROR state, all actuators off");
  m = mark();
  key('3');
  runMs(50);
  CHECK(R->state() == SystemState::ERROR, "key 3 ignored in ERROR");
  m = mark();
  key('#');
  runMs(50);
  CHECK(R->state() == SystemState::ERROR && findLine("To clear it: press * on the keypad or type 'reset'", m),
        "# in ERROR keeps the error latched and says how to clear it");
  sp[1].potOpen = false;
  runMs(1000);
  key('*');
  runMs(50);
  CHECK(R->state() == SystemState::IDLE, "* acknowledges error -> IDLE");

  printf("   AS5600 bus failure during playback\n");
  playAndTrack(false, 2.0);
  m = mark();
  bp.present = false;
  runUntil("!!! ERROR", m, 1000);
  CHECK(findLine("AS5600 encoder invalid", m), "AS5600 lost -> ERROR");
  bp.present = true;
  runMs(1500);
  key('*');
  runMs(50);
}

static void testCorruptFile() {
  printf("\n[11] Corrupted / incomplete trajectory files\n");
  std::string bad = g_lastFile;
  size_t p = bad.find('\n', bad.size() / 2);
  bad.insert(p + 1, "abc\n");
  g_fs.files["TRAJ001.CSV"] = bad;
  size_t m = mark();
  bool attachedDuring = false;
  key('3');
  for (int k = 0; k < 400 && R->state() == SystemState::PLAYBACK; ++k) { runMs(5); attachedDuring |= anyServoAttached() || driverEnabled(); }
  CHECK(findLine("malformed CSV line", m) && R->state() == SystemState::ERROR, "malformed line -> ERROR");
  CHECK(!attachedDuring, "no actuator was energised (validated before motion)");
  dumpSince(m, 3);
  key('*');

  g_fs.files["TRAJ001.CSV"] = g_lastFile.substr(0, g_lastFile.rfind("#END"));
  m = mark();
  key('3');
  runMs(2000);
  CHECK(findLine("missing #END footer", m), "truncated file (no footer) rejected");
  key('*');
  g_fs.files["TRAJ001.CSV"] = g_lastFile;
}

static void testSdFailures() {
  printf("\n[12] SD failures\n");
  size_t m = mark();
  key('1');
  runMs(2000);
  g_fs.present = false;       // card pulled while recording
  runUntil("!!! ERROR", m, 3000);
  CHECK(findLine("SD write failure", m) && R->state() == SystemState::ERROR, "card removed while teaching -> ERROR(SD write)");
  g_fs.present = true;
  CHECK(g_fs.files["LAST.TXT"] == "TRAJ001.CSV\n", "LAST.TXT still points to the previous valid file");
  key('*');
  cmd("sd");

  m = mark();
  g_fs.writeBudget = 3000;    // card full after ~3 kB
  key('1');
  runMs(3000);
  CHECK(findLine("SD write failure", m), "card full -> ERROR(SD write)");
  g_fs.writeBudget = -1;
  CHECK(g_fs.files["LAST.TXT"] == "TRAJ001.CSV\n", "LAST.TXT unchanged after card-full failure");
  key('*');
  cmd("sd");                  // card OK and initialised again

  m = mark();
  g_fs.present = false;
  key('1');                   // driver still thinks the card is there -> create fails
  runMs(10);
  CHECK(findLine("cannot create trajectory file", m) && R->state() == SystemState::IDLE, "card pulled: first attempt refused, IDLE");
  m = mark();
  const uint64_t t0 = g_simUs;
  key('1');                   // now re-initialises the card
  runMs(10);
  CHECK(findLine("SD card not available", m) && R->state() == SystemState::IDLE,
        "second attempt re-inits, refused, stays IDLE (bounded: %.0f ms)", (g_simUs - t0) / 1000.0);
  g_fs.present = true;
  m = mark();
  key('1');
  runMs(500);
  CHECK(findLine("Teaching started", m), "card re-inserted: teaching works again without manual 'sd'");
  key('*');
  g_fs.present = true;
  cmd("sd");
}

static void testWatchdogs() {
  printf("\n[13] Stall and missed-step watchdogs\n");
  sp[0].theta = 135; runMs(100);
  size_t m = mark();
  cmd("goto 1 180");
  runMs(300);
  sp[0].blocked = true;
  runUntil("!!! ERROR", m, 12000);
  CHECK(findLine("(joint 1)", m) && (findLine("stalled", m) || findLine("following", m)), "blocked joint 1 -> ERROR");
  dumpSince(m + 1, 2);
  sp[0].blocked = false;
  key('*');

  bp.theta = 0; runMs(100);
  m = mark();
  cmd("goto 5 60");
  runMs(300);
  bp.slip = 0.4;              // belt slipping / motor losing 40 % of steps
  runUntil("!!! ERROR", m, 12000);
  CHECK(findLine("mismatch", m) || findLine("following", m), "lost steps on base -> ERROR");
  dumpSince(m + 1, 2);
  CHECK(!driverEnabled(), "TB6600 disabled");
  bp.slip = 0;
  key('*');
}

static void testPowerLoss() {
  printf("\n[14] Power loss during teaching + LAST.TXT recovery\n");
  size_t m = mark();
  key('1');
  runMs(3000);
  const std::string* l = findLine("Teaching started: /", m);
  std::string orphan = l ? l->substr(l->find('/') + 1, 11) : "";
  m = mark();
  reboot();                   // power cut: no footer, LAST untouched
  CHECK(findLine("Last trajectory: /TRAJ001.CSV", m), "after reboot LAST is still TRAJ001 (orphan %s ignored)", orphan.c_str());
  CHECK(findLine("EEPROM calibration: loaded", m), "calibration restored from EEPROM");
  g_fs.files.erase("LAST.TXT");
  m = mark();
  reboot();
  CHECK(findLine("recovered last valid trajectory: /TRAJ001.CSV", m), "missing LAST.TXT -> recovery scan finds newest valid file");
  CHECK(g_fs.files["LAST.TXT"] == "TRAJ001.CSV\n", "LAST.TXT rewritten");
}

static void testTiming() {
  printf("\n[15] Loop timing during playback\n");
  cmd("status");
  playAndTrack(false, 4.0);
  size_t m = mark();
  cmd("status");
  const std::string* l = findLine("Loop: ", m);
  if (l) printf("      %s\n", l->c_str());
  printf("      step ISR calls so far: %llu\n", (unsigned long long)g_isrCount);
  key('#');
  runMs(100);
}

static void testEepromMedium() {
  printf("\n[16] Keypad B: recording medium = Arduino EEPROM\n");
  size_t m = mark();
  key('B');
  CHECK(findLine("Recording medium: Arduino EEPROM", m) && R->medium() == Medium::EEPROM_INTERNAL, "key B selects the Arduino EEPROM");
  dumpSince(m + 1, 1);
  CHECK(EEPROM.mem[EEPROM_SETTINGS_ADDR] == 0xB5 && EEPROM.mem[EEPROM_SETTINGS_ADDR + 1] == 1, "selection stored in EEPROM");

  // Teach with the SD card removed: the EEPROM path must not need it.
  const size_t filesBefore = g_fs.files.size();
  g_fs.present = false;
  for (int i = 0; i < 4; ++i) sp[i].theta = 135;
  bp.theta = 0;
  runMs(200);
  m = mark();
  key('1');
  CHECK(findLine("Teaching started: Arduino EEPROM", m), "teaching starts on EEPROM with the SD card removed");
  const uint64_t t0 = g_simUs;
  g_script = [t0]() {
    const double t = (g_simUs - t0) / 1e6;
    for (int i = 0; i < 4; ++i) sp[i].theta = humanServo(i, t);
    bp.theta = humanBase(t);
  };
  uint64_t maxPass = 0;
  while (g_simUs - t0 < 10000000) {
    g_script();
    const uint64_t a = g_simUs;
    pass();
    maxPass = (std::max)(maxPass, g_simUs - a);
  }
  g_script = nullptr;
  m = mark();
  key('2');
  const std::string* l = findLine("Trajectory saved: Arduino EEPROM", m);
  int samples = 0;
  if (l) sscanf(l->c_str(), "Trajectory saved: Arduino EEPROM (%d", &samples);
  dumpSince(m + 1, 2);
  CHECK(l && samples >= 198 && samples <= 202, "10 s at 20 Hz -> %d samples stored and verified", samples);
  CHECK(maxPass < 5000, "recording never blocks the loop: longest pass %.2f ms (byte writes run in the background)",
        maxPass / 1000.0);
  CHECK(g_fs.files.size() == filesBefore, "nothing written to the SD card");
  g_fs.present = true;

  printf("   playback from EEPROM\n");
  m = mark();
  TrackStats st = playAndTrack(true);
  runUntil("Playback finished", m, 5000);
  CHECK(findLine("Playback: validating Arduino EEPROM", m) && findLine("Playback finished", m), "played back from EEPROM");
  for (int j = 0; j < 5; ++j)
    printf("        J%d  max %.2f  rms %.2f  | after 1 s: max %.2f deg\n", j + 1, st.maxErr[j],
           st.n ? sqrt(st.sumSq[j] / st.n) : 0, st.ssMax[j]);
  double worstServo = 0;
  for (int j = 0; j < 4; ++j) worstServo = (std::max)(worstServo, st.ssMax[j]);
  CHECK(worstServo < 3.0 && st.ssMax[4] < 2.0, "tracking vs original motion: servos %.2f, base %.2f deg (20 Hz, 0.25 deg steps; limits 3 / 2)",
        worstServo, st.ssMax[4]);

  m = mark();
  reboot();
  CHECK(findLine("Recording medium: Arduino EEPROM", m) && findLine("stored: ", m), "after power cycle: medium and trajectory kept");
  dumpSince(lineTime("Recording medium", m) ? m : m, 0);
  CHECK(findLine("EEPROM calibration: loaded", m), "calibration record untouched by the trajectory");

  EEPROM.mem[EEPROM_TRAJ_ADDR + 16 + 10 + 300] ^= 0x40;   // flip one bit in the data
  m = mark();
  bool energised = false;
  key('3');
  for (int k = 0; k < 200 && R->state() == SystemState::PLAYBACK; ++k) { runMs(5); energised |= anyServoAttached() || driverEnabled(); }
  CHECK(findLine("CRC mismatch", m) && R->state() == SystemState::ERROR && !energised, "corrupted EEPROM data -> ERROR before any motion");
  key('*');

  m = mark();
  key('1');
  runMs(1000);
  key('*');
  m = mark();
  key('3');
  runMs(50);
  CHECK(findLine("no trajectory stored in the Arduino EEPROM", m), "cancelled recording leaves no stale trajectory");

  m = mark();
  key('1');
  runUntil("Trajectory saved", m, 40000);
  l = findLine("Trajectory saved", m);
  if (l) printf("      | %s\n", l->c_str());
  CHECK(findLine("EEPROM full", m) && findLine("Arduino EEPROM (712 samples", m), "EEPROM full at 712 samples (35.6 s) -> stopped and saved");
  m = mark();
  reboot();
  CHECK(findLine("EEPROM calibration: loaded", m), "full EEPROM trajectory does not overlap the calibration");

  m = mark();
  key('B');
  CHECK(findLine("Recording medium: SD card", m) && R->medium() == Medium::SD_CARD, "key B switches back to the SD card");
  m = mark();
  key('3');
  runUntil("Moving to start", m, 10000);
  CHECK(findLine("Playback: validating /TRAJ001.CSV", m), "key 3 now plays the SD trajectory again");
  key('#');
  runMs(100);
}

static void testPotAtRail() {
  printf("\n[17] Pot used to the end of its track (joint 4 reaches raw 1023 at one end)\n");
  const double r0 = sp[3].r0;
  sp[3].r0 = 1050;                 // reversed pot: joint 4 low end now at raw 1023
  sp[3].theta = 8;
  runMs(300);
  size_t m = mark();
  cmd("pot 4");
  CHECK(findLine("INVALID", m), "old calibration (end inside the track): raw 1023 -> INVALID");
  cmd("cal pot 4 lo 8");
  sp[3].theta = 200;
  runMs(100);
  m = mark();
  cmd("cal pot 4 hi 200");
  CHECK(findLine("NOTE: a calibration point is at the end", m), "calibration reports the end-of-track point");
  sp[3].theta = 8;
  runMs(400);
  CHECK(R->pots_[3].isValid() && fabs(R->jointAngle(3) - 8) < 1.0,
        "raw 1023 accepted at the calibrated end: valid, angle %.2f (true 8)", R->jointAngle(3));
  sp[3].theta = 100;
  runMs(400);
  CHECK(R->pots_[3].isValid() && fabs(R->jointAngle(3) - 100) < 1.0, "mid-range angle %.2f (true 100)", R->jointAngle(3));
  sp[0].potOpen = true;
  runMs(200);
  CHECK(!R->pots_[0].isValid(), "POT1 (calibrated inside its track) still faults on an open wiper");
  sp[0].potOpen = false;
  cmd("cal defaults");
  sp[3].theta = 8;
  runMs(400);
  CHECK(!R->pots_[3].isValid(), "uncalibrated defaults: a pot stuck at 1023 is still reported");
  sp[3].r0 = r0;
}

static void testPotSpikes() {
  printf("\n[19] Pot with noise spikes (contact noise / servo supply interference)\n");
  sp[0].theta = 135;
  sp[0].potOpen = true;
  runMs(200);
  size_t m = mark();
  cmd("status");
  CHECK(!R->pots_[0].isValid() && findLine("reason: stuck at 0/1023", m),
        "status shows why a joint is FAULT");
  sp[0].potOpen = false;
  g_potSpike[0] = 80;                 // 8 % of all readings are +-150..300 count spikes
  runMs(1000);
  const float expect = R->pots_[0].rawToAngle(sp[0].r0 + sp[0].s * sp[0].theta);
  CHECK(R->pots_[0].isValid() && fabs(R->jointAngle(0) - expect) < 1.0f,
        "8 %% spikes: valid again, angle %.2f (true %.2f) - spikes rejected, not averaged in",
        R->jointAngle(0), expect);
  cmd("pot 1");                       // clears the statistics
  const long s0 = g_spikeCount[0];
  runMs(500);
  m = mark();
  cmd("pot 1");
  const long injected = g_spikeCount[0] - s0;
  const std::string* l = findLine("since last check", m);
  CHECK(l && l->find("jump 0,") == std::string::npos && findLine("-> noise spikes", m),
        "'pot 1' counts the spikes: %s (injected %ld)", l ? l->c_str() + 2 : "?", injected);
  sp[0].potFloat = true;              // open wiper without pull-down: random readings
  runMs(300);
  CHECK(!R->pots_[0].isValid(), "floating wiper (random readings) still -> invalid");
  sp[0].potFloat = false;
  g_potSpike[0] = 0;
  runMs(300);
  CHECK(R->pots_[0].isValid(), "clean again -> valid");

  // The real robot: POT1 calibrated "0..60 deg" over only 63 counts (the pot
  // barely turned), later reading outside that range -> INVALID for good.
  sp[0].theta = 130; runMs(50);
  cmd("cal pot 1 lo 0");
  sp[0].theta = 150; runMs(50);      // pot turned only 20 deg = 64 counts
  m = mark();
  cmd("cal pot 1 hi 60");
  CHECK(findLine("WARNING: the pot hardly turned", m), "pot that barely turned during 'cal pot' -> warning");
  sp[0].theta = 110;
  runMs(300);
  cmd("pot 1");
  m = mark();
  cmd("pot 1");
  const std::string* w = findLine("would be", m);
  CHECK(!R->pots_[0].isValid() && w, "out-of-range reading explained:%s", w ? w->c_str() + 4 : " ?");
  m = mark();
  cmd("mon raw 50");
  runMs(120);
  cmd("mon off");
  const std::string* r = findLine("R1:", m);
  int r1 = -1;
  if (r) sscanf(r->c_str(), "R1:%d", &r1);
  CHECK(abs(r1 - 412) <= 3, "'mon raw' shows raw counts (true R1 = 412 +- noise): %s", r ? r->c_str() : "?");
  sp[0].theta = 100; runMs(50);
  cmd("cal pot 1 lo 0");
  sp[0].theta = 160; runMs(50);
  m = mark();
  cmd("cal pot 1 hi 60");
  sp[0].theta = 130;
  runMs(300);
  CHECK(!findLine("WARNING", m) && R->pots_[0].isValid() && fabs(R->jointAngle(0) - 30) < 1.0,
        "recalibrated over the real range: valid, angle %.2f (true 30)", R->jointAngle(0));
}

static void testMigration() {
  printf("\n[18] Calibration from firmware 1.x (format v2) is converted, not lost\n");
  CalV2::CalibrationData old;
  memset(&old, 0, sizeof(old));
  old.magic = 0x35424F52UL; old.version = 2; old.size = sizeof(old); old.samplePeriodMs = 20;
  old.flags = CAL_POT(0) | CAL_POT(1) | CAL_SERVO(1) | CAL_ENC_ZERO | CAL_STEPPER | CAL_LIMIT(0);
  old.pot[0].rawMin = 175; old.pot[0].rawMax = 912; old.pot[0].angleMax = 180;
  old.servo[0].stopPWM = 1500; old.servo[0].minAngle = 2; old.servo[0].maxAngle = 58;
  old.servo[0].deadband = 1.5f; old.servo[0].kp = 4; old.servo[0].maxSpeed = 30;
  old.servo[1].stopPWM = 1515; old.servo[1].minEffort = 9; old.servo[1].inverted = 1;
  old.servo[1].minAngle = 2; old.servo[1].maxAngle = 178; old.servo[1].deadband = 1.5f; old.servo[1].kp = 4;
  old.enc.zeroOffset = 1234;
  old.crc = CalibrationStore::crc16(reinterpret_cast<const uint8_t*>(&old), offsetof(CalV2::CalibrationData, crc));
  memcpy(EEPROM.mem, &old, sizeof(old));
  size_t m = mark();
  reboot();
  const CalibrationData& d = R->cal_.data;
  CHECK(findLine("converted from firmware 1.x", m) != nullptr, "old record detected and converted");
  CHECK(d.pot[0].rawMin == 175 && d.pot[0].rawMax == 912 && d.servo[1].stopPWM == 1515 && d.servo[1].effortUp == 9 &&
        d.servo[1].inverted == 1 && d.enc.zeroOffset == 1234, "pot, calibrated servo 2 and encoder zero kept");
  CHECK(d.servo[0].stopPWM == 1472 && d.servo[0].maxAngle == 58, "uncalibrated servo 1: limits kept, stop = write(90)");
  CHECK((d.flags & CAL_STEPPER) == 0 && (d.flags & CAL_SERVO(1)) && (d.flags & CAL_LIMIT(0)),
        "flags kept; stepper must be re-measured with 'cal step auto'");
  m = mark();
  reboot();
  CHECK(findLine("EEPROM calibration: loaded", m) != nullptr, "converted record was saved in the new format");
}

int main(int argc, char** argv) {
  g_timer3Isr = TIMER3_CAPT_vect;
  g_echo = argc > 1 && std::string(argv[1]) == "-v";
  printf("=== Host simulation of RobotArm5Axis firmware ===\n");
  testCsvUnits();
  testBoot();
  testPots();
  testServoNeutral();
  testServoCalHard();
  testEncoder();
  testStepper();
  testClosedLoop();
  testWriteAngleUnits();
  testTeaching();
  testPlayback();
  testEstop();
  testSensorFault();
  testCorruptFile();
  testSdFailures();
  testWatchdogs();
  testPowerLoss();
  testTiming();
  testEepromMedium();
  testPotAtRail();
  testPotSpikes();
  testMigration();
  printf("\n=== %d passed, %d failed (simulated time %.1f s) ===\n", g_pass, g_fail, g_simUs / 1e6);
  return g_fail ? 1 : 0;
}
