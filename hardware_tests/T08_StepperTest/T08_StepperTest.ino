// =============================================================================
// T08_StepperTest - NEMA17 + TB6600 (PUL+ = D5, DIR+ = D6, ENA+ = D7)
// with the AS5600 (if present) as an independent measurement of every move.
//
// Purpose: check driver wiring and current setting, direction, smooth
// acceleration, and confirm steps/rev x microstepping x gear ratio: after each
// move the commanded angle is compared with the AS5600 measurement.
//
// Wiring ("common cathode"): PUL-, DIR-, ENA- to Mega GND; PUL+ D5, DIR+ D6,
// ENA+ D7. ENA HIGH = driver off (motor free). For "common anode" wiring
// (PUL+, DIR+, ENA+ to 5 V, minus inputs to the pins) set COMMON_ANODE = true.
// BEFORE powering the driver (9..42 V DC): set the motor current with SW4..SW6
// (at most the motor's rated current), and the microstepping with SW1..SW3 to
// the value you enter with "u". Never plug/unplug the motor with power on.
//
// Serial Monitor: 115200 baud, line ending "Newline".
// Commands:
//   e / d        enable / disable driver     m N      move N steps (+/-)
//   t DEG        move DEG joint degrees       s        stop (decelerate)
//   x            emergency: halt + disable    v SPS    max speed (steps/s)
//   a SPS2       acceleration (steps/s^2)     r        reverse DIR polarity
//   n SPR        full steps per rev (200)     u MICRO  microstepping (1..32)  
//   g RATIO      gear ratio motor:joint       z        zero step counter + encoder
//   ?            status                       h        help
// An empty line (just Enter) also halts the motor.
// =============================================================================
#include <Wire.h>

const uint8_t PIN_STEP = 5, PIN_DIR = 6, PIN_ENABLE = 7;
const uint8_t SERVO_PIN[4] = {10, 11, 8, 9};   // servos 1..4
const bool COMMON_ANODE = false;               // see wiring above
const uint8_t ENA_OFF  = COMMON_ANODE ? LOW : HIGH;
const uint8_t ENA_ON   = COMMON_ANODE ? HIGH : LOW;
const uint8_t PUL_IDLE = COMMON_ANODE ? HIGH : LOW;
const uint8_t PUL_ON   = COMMON_ANODE ? LOW : HIGH;
const uint8_t AS5600_ADDR = 0x36;
const float MIN_SPS = 40;

bool enabled = false, invertDir = false, moving = false, stopping = false;
long pos = 0, target = 0, moveStart = 0;
float vmax = 400, accel = 800, v = 0;
uint16_t spr = 200;
uint8_t micro = 16;
float gear = 1.0f;
uint32_t lastStepUs = 0, lastProfileUs = 0, lastEncMs = 0;
int8_t dir = 1;

bool encPresent = false;
uint16_t encLastRaw = 0;
int32_t encAccum = 0;
float encAtMoveStart = 0;

char line[24];
uint8_t len = 0;

float stepsPerDeg() { return spr * (float)micro * gear / 360.0f; }

// ---- AS5600 (unwrapped counts) ---------------------------------------------
int16_t encRaw() {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(0x0C);
  if (Wire.endTransmission(false) != 0) { Wire.clearWireTimeoutFlag(); return -1; }
  if (Wire.requestFrom(AS5600_ADDR, (uint8_t)2) != 2) return -1;
  const uint8_t hi = Wire.read(), lo = Wire.read();
  return ((uint16_t)(hi & 0x0F) << 8) | lo;
}
void encUpdate() {
  const int16_t r = encRaw();
  if (r < 0) return;
  int16_t d = r - (int16_t)encLastRaw;
  if (d > 2048) d -= 4096; else if (d < -2048) d += 4096;
  encAccum += d;
  encLastRaw = r;
}
float encDeg() { return encAccum * 360.0f / 4096.0f; }

// ---- motion ------------------------------------------------------------------
void setEnable(bool on) {
  digitalWrite(PIN_ENABLE, on ? ENA_ON : ENA_OFF);
  enabled = on;
  Serial.println(on ? F("Driver ENABLED (holding torque).") : F("Driver disabled (shaft free)."));
}

void halt() { moving = stopping = false; v = 0; target = pos; }

void startMove(long steps) {
  if (!enabled) { Serial.println(F("Driver disabled - send 'e' first.")); return; }
  if (moving) { Serial.println(F("Busy - wait or send 's'.")); return; }
  if (steps == 0) return;
  target = pos + steps;
  dir = steps > 0 ? 1 : -1;
  digitalWrite(PIN_DIR, ((dir > 0) != invertDir) ? HIGH : LOW);
  delayMicroseconds(10);                        // DIR setup time (TB6600 >= 5 us)
  moveStart = pos;
  encAtMoveStart = encDeg();
  v = MIN_SPS;
  moving = true;
  stopping = false;
  lastStepUs = lastProfileUs = micros();
  Serial.print(F("Move ")); Serial.print(steps); Serial.print(F(" steps = "));
  Serial.print(steps / stepsPerDeg(), 2); Serial.println(F(" joint deg"));
}

void finishMove() {
  moving = stopping = false;
  v = 0;
  const long done = pos - moveStart;
  const float cmdDeg = done / stepsPerDeg();
  Serial.print(F("Done: ")); Serial.print(done); Serial.print(F(" steps = ")); Serial.print(cmdDeg, 2); Serial.print(F(" deg commanded"));
  if (encPresent) {
    for (uint8_t i = 0; i < 3; ++i) { delay(3); encUpdate(); }
    const float meas = encDeg() - encAtMoveStart;
    Serial.print(F(", AS5600 measured ")); Serial.print(meas, 2); Serial.println(F(" deg"));
    if (fabs(meas) > 1.0f) {
      Serial.print(F("  -> effective steps per joint revolution: ")); Serial.print(done * 360.0f / meas, 0);
      Serial.print(F(" (configured ")); Serial.print(spr * (float)micro * gear, 0); Serial.println(F(")"));
      if (meas * cmdDeg < 0) Serial.println(F("  -> direction opposite to the encoder: use 'cal step dir 1' or 'cal enc dir 1' in the firmware"));
    } else if (fabs(cmdDeg) > 5) {
      Serial.println(F("  -> encoder did not see the motion: motor not turning (TB6600 current too low? driver power off? ENA wiring?) or magnet not on this shaft"));
    }
  } else {
    Serial.println(F(" (no AS5600 - mark the shaft to check the angle by eye)"));
  }
}

void stepperUpdate() {
  if (!moving) return;
  const uint32_t now = micros();
  const float dt = (now - lastProfileUs) * 1e-6f;
  lastProfileUs = now;
  const long remaining = labs(target - pos);
  if (remaining == 0) { finishMove(); return; }
  // trapezoid: accelerate, cruise at vmax, decelerate to stop exactly on target
  const float vStop = sqrtf(2.0f * accel * remaining);
  if (stopping) v -= accel * dt;
  else v += accel * dt;
  if (v > vmax) v = vmax;
  if (v > vStop) v = vStop;
  if (v < MIN_SPS) {
    if (stopping) { target = pos; finishMove(); return; }
    v = MIN_SPS;
  }
  if (now - lastStepUs >= (uint32_t)(1e6f / v)) {
    lastStepUs = now;
    digitalWrite(PIN_STEP, PUL_ON);
    delayMicroseconds(5);                       // TB6600: pulse >= 2.5 us
    digitalWrite(PIN_STEP, PUL_IDLE);
    pos += dir;
  }
}

void status() {
  Serial.print(F("driver ")); Serial.print(enabled ? F("ENABLED") : F("disabled"));
  Serial.print(F(" | pos ")); Serial.print(pos); Serial.print(F(" steps = ")); Serial.print(pos / stepsPerDeg(), 2);
  Serial.print(F(" deg | vmax ")); Serial.print(vmax, 0); Serial.print(F(" sps accel ")); Serial.print(accel, 0);
  Serial.print(F(" | ")); Serial.print(spr); Serial.print(F(" spr x1/")); Serial.print(micro);
  Serial.print(F(" x gear ")); Serial.print(gear, 3); Serial.print(F(" = ")); Serial.print(stepsPerDeg(), 3);
  Serial.print(F(" steps/deg | DIR inverted ")); Serial.print(invertDir);
  if (encPresent) { Serial.print(F(" | AS5600 ")); Serial.print(encDeg(), 2); Serial.print(F(" deg")); }
  else Serial.print(F(" | AS5600 not found"));
  Serial.println();
}

void printHelp() {
  Serial.println(F("\n=== T08 STEPPER TEST ==="));
  Serial.println(F("e/d enable/disable | m N steps | t DEG degrees | s stop | x halt+disable | Enter = halt"));
  Serial.println(F("v SPS speed | a SPS2 accel | r reverse DIR | n SPR | u MICRO | g RATIO | z zero | ? status"));
  Serial.println(F("Suggested sequence: e, t 90, t -90, t 360 (if the joint allows), compare with AS5600."));
}

bool readLine() {
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { line[len] = 0; len = 0; return true; }
    if (len < sizeof(line) - 1) line[len++] = c;
  }
  return false;
}

void handle() {
  const char* arg = line + 1;
  switch (line[0]) {
    case 0:   halt(); Serial.println(F("HALT")); break;
    case 'e': setEnable(true); break;
    case 'd': halt(); setEnable(false); break;
    case 'x': halt(); setEnable(false); Serial.println(F("EMERGENCY HALT")); break;
    case 's': if (moving) { stopping = true; Serial.println(F("decelerating...")); } break;
    case 'm': startMove(atol(arg)); break;
    case 't': startMove(lround(atof(arg) * stepsPerDeg())); break;
    case 'v': { const float x = atof(arg); if (x >= MIN_SPS && x <= 4000) vmax = x; status(); break; }
    case 'a': { const float x = atof(arg); if (x >= 10 && x <= 20000) accel = x; status(); break; }
    case 'r': invertDir = !invertDir; status(); break;
    case 'n': { const int x = atoi(arg); if (x > 0 && x <= 10000) spr = x; status(); break; }
    case 'u': { const int x = atoi(arg); if (x == 1 || x == 2 || x == 4 || x == 8 || x == 16 || x == 32) micro = x; else Serial.println(F("1,2,4,8,16,32")); status(); break; }
    case 'g': { const float x = atof(arg); if (x > 0.01f && x < 1000) gear = x; status(); break; }
    case 'z': pos = target = 0; encAccum = 0; status(); break;
    case '?': status(); break;
    case 'h': printHelp(); break;
    default: Serial.println(F("? (h for help)")); break;
  }
}

void setup() {
  digitalWrite(PIN_ENABLE, ENA_OFF); pinMode(PIN_ENABLE, OUTPUT);   // disabled
  digitalWrite(PIN_STEP, PUL_IDLE);  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);    digitalWrite(PIN_DIR, LOW);
  for (uint8_t i = 0; i < 4; ++i) { pinMode(SERVO_PIN[i], OUTPUT); digitalWrite(SERVO_PIN[i], LOW); }  // servos idle
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);
  const int16_t r = encRaw();
  encPresent = r >= 0;
  if (encPresent) encLastRaw = r;
  printHelp();
  status();
}

void loop() {
  if (readLine()) handle();
  stepperUpdate();
  // Track the encoder often enough to unwrap (every 5 ms) - short I2C read at 400 kHz.
  if (encPresent && millis() - lastEncMs >= 5) { lastEncMs = millis(); encUpdate(); }
}
