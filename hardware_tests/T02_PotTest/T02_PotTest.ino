// =============================================================================
// T02_PotTest - joint position potentiometers POT1..POT4 (A0..A3).
// Nothing is driven: move each joint BY HAND through its full range.
//
// Shows per pot: averaged raw value, min/max seen, span, noise, status.
// Use it to find the raw values at the joint's mechanical ends and to check
// that the pot never reaches its own end stop (raw 0 or 1023) inside the
// joint's range.
//
// Serial Monitor: 115200 baud, line ending "Newline".
// Commands:  h help | r reset min/max | p pause/resume
//            1..4 fast stream of one pot (for Serial Plotter) | 0 table of all
// =============================================================================

const uint8_t POT_PIN[4] = {A0, A1, A2, A3};
// true = this pot legitimately reaches 0/1023 at one end of its joint range:
// shown as "END" instead of RAIL/EDGE.
const bool POT_END_AT_RAIL[4] = {false, false, false, true};
const uint8_t SERVO_PIN[4] = {10, 11, 8, 9};   // servos 1..4
const uint8_t PIN_ENABLE = 7;     // TB6600 ENA+
const uint8_t SAMPLES = 16;
const int RAIL_LOW = 2, RAIL_HIGH = 1021;
const int NOISE_WARN = 6;          // peak-to-peak counts while the joint is still
const int FLOAT_LIMIT = 100;       // p-p above this = input not connected (floating)
const int EDGE_LOW = 30, EDGE_HIGH = 993;   // close to the ends of the pot track
const float POT_TRAVEL_DEG = 270;  // typical pot, only for the rough degree estimate

int seenMin[4], seenMax[4];
uint8_t focus = 0;
bool paused = false;
uint32_t lastPrint = 0;
char line[16];
uint8_t len = 0;

void resetMinMax() {
  for (uint8_t i = 0; i < 4; ++i) { seenMin[i] = 1023; seenMax[i] = 0; }
  Serial.println(F("min/max reset."));
}

void readPot(uint8_t i, int& avg, int& p2p) {
  long sum = 0;
  int lo = 1023, hi = 0;
  for (uint8_t s = 0; s < SAMPLES; ++s) {
    const int r = analogRead(POT_PIN[i]);
    sum += r; lo = min(lo, r); hi = max(hi, r);
  }
  avg = (int)((sum + SAMPLES / 2) / SAMPLES);
  p2p = hi - lo;
  if (avg < seenMin[i]) seenMin[i] = avg;
  if (avg > seenMax[i]) seenMax[i] = avg;
}

void printHelp() {
  Serial.println(F("\n=== T02 POTENTIOMETER TEST ==="));
  Serial.println(F("Move each joint by hand through its whole range."));
  Serial.println(F("h help | r reset min/max | p pause | 1..4 plot one pot | 0 all pots"));
  Serial.println(F("Status: OK | NOISY (check GND & wiper) | FLOAT (wiper wire open: value jumps randomly)"));
  Serial.println(F("        EDGE (near the end of the pot track) | RAIL (stuck at 0/1023: pot end not connected,"));
  Serial.println(F("        wiper on an end pin, or pot at its end stop). Pots must be powered from the Mega 5V."));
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

void setup() {
  pinMode(PIN_ENABLE, OUTPUT); digitalWrite(PIN_ENABLE, HIGH);   // stepper off
  for (uint8_t i = 0; i < 4; ++i) { pinMode(SERVO_PIN[i], OUTPUT); digitalWrite(SERVO_PIN[i], LOW); }
  Serial.begin(115200);
  resetMinMax();
  printHelp();
}

void loop() {
  if (readLine()) {
    switch (line[0]) {
      case 'h': printHelp(); break;
      case 'r': resetMinMax(); break;
      case 'p': paused = !paused; Serial.println(paused ? F("paused") : F("running")); break;
      case '0': case '1': case '2': case '3': case '4': focus = line[0] - '0'; break;
      default: break;
    }
  }
  if (paused) return;

  if (focus) {                      // Serial Plotter stream, 50 Hz
    if (millis() - lastPrint < 20) return;
    lastPrint = millis();
    int avg, p2p;
    readPot(focus - 1, avg, p2p);
    Serial.print(F("raw:")); Serial.print(avg);
    Serial.print(F(" min:")); Serial.print(seenMin[focus - 1]);
    Serial.print(F(" max:")); Serial.println(seenMax[focus - 1]);
    return;
  }

  if (millis() - lastPrint < 300) return;
  lastPrint = millis();
  char buf[96];
  for (uint8_t i = 0; i < 4; ++i) {
    int avg, p2p;
    readPot(i, avg, p2p);
    const int span = seenMax[i] - seenMin[i];
    const bool atEnd = avg <= RAIL_LOW || avg >= RAIL_HIGH || avg < EDGE_LOW || avg > EDGE_HIGH;
    const char* status = (atEnd && POT_END_AT_RAIL[i] && p2p <= FLOAT_LIMIT) ? "END  "
                       : (avg <= RAIL_LOW || avg >= RAIL_HIGH) ? "RAIL "
                       : p2p > FLOAT_LIMIT                    ? "FLOAT"
                       : p2p > NOISE_WARN                     ? "NOISY"
                       : (avg < EDGE_LOW || avg > EDGE_HIGH)  ? "EDGE "
                                                              : "OK   ";
    snprintf(buf, sizeof(buf), "POT%u raw %4d | min %4d max %4d span %4d (~%3d deg) | noise %2d | %s",
             i + 1, avg, seenMin[i], seenMax[i], span < 0 ? 0 : span,
             span < 0 ? 0 : (int)(span * POT_TRAVEL_DEG / 1023.0f), p2p, status);
    Serial.println(buf);
  }
  Serial.println();
}
