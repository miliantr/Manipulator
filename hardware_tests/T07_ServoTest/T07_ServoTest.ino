// =============================================================================
// T07_ServoTest - one continuous-rotation servo at a time, OPEN LOOP, with the
// joint's own potentiometer displayed as feedback.
//
// Purpose: find each servo's neutral (stop) pulse, check rotation direction
// versus the pot, and confirm the pot is really coupled to that servo.
//   * Ra C servo does not go to an angle: the pulse sets SPEED and DIRECTION
//   * neutral = middle of the pulse band in which the pot reads STILL
//   * note the value for the main firmware: "cal servo N stop <us>"
//     (or let the firmware find it: "cal servo N auto")
//
// SAFETY: servo supply separate, common GND. Motion stops automatically after
// 15 s without a command, and when the pot leaves the guard band (default raw
// 60..960) - set the guard to the joint's safe range with "g LO HI".
// "x" or an empty line stops immediately.
//
// Serial Monitor: 115200 baud, line ending "Newline".
// Commands:
//   s N      select servo N (1..4)          p P    run at pulse P: 0..180 = myservo.write(P),
//                                                  544..2400 = microseconds
//   + / -    pulse +-2 us                    > / <  pulse +-10 us
//   x        stop (servo detached)           g LO HI  pot guard band (raw)
//   h        help
// =============================================================================
#include <Servo.h>

const uint8_t SERVO_PIN[4] = {10, 11, 8, 9};   // servos 1..4
const uint8_t POT_PIN[4]   = {A0, A1, A2, A3};
const uint8_t PIN_ENABLE   = 7;    // TB6600 ENA+
const uint16_t PULSE_MIN = 544, PULSE_MAX = 2400;   // Servo::write(0..180) range

// 0..180 -> same pulse as myservo.write(v) (library formula), otherwise microseconds.
uint16_t toPulse(int v) {
  if (v >= 0 && v <= 180) return (uint16_t)((long)v * (2400L - 544L) / 180L + 544L);
  return (uint16_t)v;
}
const uint32_t TIMEOUT_MS = 15000;
const float STILL_THRESHOLD = 3.0f;   // raw counts per second

Servo servo;
uint8_t sel = 0;             // 0-based
uint16_t pulse = 1500;
bool running = false;
uint32_t lastCmdMs = 0, lastPrint = 0;
int guardLo = 60, guardHi = 960;
float potFilt = 0, potPrevPrint = 0;
char line[24];
uint8_t len = 0;

int readPot() {
  long s = 0;
  for (uint8_t i = 0; i < 8; ++i) s += analogRead(POT_PIN[sel]);
  return (int)(s / 8);
}

void stopServo(const __FlashStringHelper* why) {
  if (servo.attached()) servo.detach();
  digitalWrite(SERVO_PIN[sel], LOW);
  if (running) { Serial.print(F("STOP: ")); Serial.println(why); }
  running = false;
}

void runPulse(uint16_t us) {
  pulse = constrain(us, PULSE_MIN, PULSE_MAX);
  const int p = readPot();
  if (p < guardLo || p > guardHi) {
    Serial.println(F("Refused: pot outside guard band - move the joint to mid-range by hand."));
    return;
  }
  servo.writeMicroseconds(pulse);          // preload before attach (no 1500 us glitch)
  if (!servo.attached()) servo.attach(SERVO_PIN[sel]);
  running = true;
  lastCmdMs = millis();
  Serial.print(F("Servo ")); Serial.print(sel + 1); Serial.print(F(" pulse ")); Serial.print(pulse); Serial.println(F(" us"));
}

void printHelp() {
  Serial.println(F("\n=== T07 SERVO TEST (open loop, pot as feedback) ==="));
  Serial.println(F("s N select | p P run (P = 0..180 like myservo.write, or 544..2400 us) | +/- 2us | >/< 10us"));
  Serial.println(F("x stop | g LO HI guard | h help"));
  Serial.println(F("Find the pulse band where the pot is STILL; neutral = middle of that band."));
  Serial.print(F("Selected servo ")); Serial.print(sel + 1); Serial.print(F(" (pin D")); Serial.print(SERVO_PIN[sel]);
  Serial.print(F(", pot A")); Serial.print(sel); Serial.print(F("), guard raw ")); Serial.print(guardLo);
  Serial.print(F("..")); Serial.println(guardHi);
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
  switch (line[0]) {
    case 0:
    case 'x': stopServo(F("user")); break;
    case 'h': printHelp(); break;
    case 's': {
      const int n = atoi(line + 1);
      if (n < 1 || n > 4) { Serial.println(F("servo 1..4")); break; }
      stopServo(F("servo changed"));
      sel = n - 1;
      potFilt = potPrevPrint = readPot();
      printHelp();
      break;
    }
    case 'p': runPulse(toPulse(atoi(line + 1))); break;
    case '+': runPulse(pulse + 2); break;
    case '-': runPulse(pulse - 2); break;
    case '>': runPulse(pulse + 10); break;
    case '<': runPulse(pulse - 10); break;
    case 'g': {
      int lo, hi;
      if (sscanf(line + 1, "%d %d", &lo, &hi) == 2 && lo >= 3 && hi <= 1020 && lo < hi) {
        guardLo = lo; guardHi = hi;
        Serial.print(F("guard ")); Serial.print(lo); Serial.print(F("..")); Serial.println(hi);
      } else Serial.println(F("g LO HI  (3 <= LO < HI <= 1020)"));
      break;
    }
    default: Serial.println(F("? (h for help)")); break;
  }
}

void setup() {
  pinMode(PIN_ENABLE, OUTPUT); digitalWrite(PIN_ENABLE, HIGH);   // stepper off
  for (uint8_t i = 0; i < 4; ++i) { pinMode(SERVO_PIN[i], OUTPUT); digitalWrite(SERVO_PIN[i], LOW); }
  Serial.begin(115200);
  potFilt = potPrevPrint = readPot();
  printHelp();
}

void loop() {
  if (readLine()) handle();

  const int p = readPot();
  potFilt += 0.2f * (p - potFilt);

  if (running) {
    if (p < guardLo || p > guardHi) stopServo(F("pot left the guard band"));
    else if (millis() - lastCmdMs > TIMEOUT_MS) stopServo(F("15 s without a command"));
  }

  if (millis() - lastPrint < 250) return;
  const float dt = (millis() - lastPrint) / 1000.0f;
  lastPrint = millis();
  const float speed = (potFilt - potPrevPrint) / dt;   // raw counts per second
  potPrevPrint = potFilt;
  Serial.print(F("S")); Serial.print(sel + 1);
  Serial.print(running ? F(" RUN  ") : F(" off  "));
  Serial.print(F("pulse ")); Serial.print(pulse);
  Serial.print(F(" us | pot raw ")); Serial.print((int)potFilt);
  Serial.print(F(" | speed ")); Serial.print(speed, 1); Serial.print(F(" raw/s | "));
  if (fabs(speed) < STILL_THRESHOLD) Serial.println(F("STILL"));
  else Serial.println(speed > 0 ? F("MOVING (pot increasing)") : F("MOVING (pot decreasing)"));
}
