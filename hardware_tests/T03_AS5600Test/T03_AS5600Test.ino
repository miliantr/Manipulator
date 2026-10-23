// =============================================================================
// T03_AS5600Test - AS5600 magnetic encoder on the base axis (I2C D20/D21).
// Nothing is driven: turn the base BY HAND (TB6600 is kept disabled).
//
// Shows: I2C scan, raw angle (0..4095), degrees, unwrapped multi-turn angle
// relative to a software zero, magnet status (MD/ML/MH), AGC, magnitude,
// read time and I2C error count.
//
// Serial Monitor: 115200 baud, line ending "Newline".
// Commands: h help | s I2C scan | z zero here | d reverse direction
//           f fast stream (Serial Plotter) on/off
// =============================================================================
#include <Wire.h>

const uint8_t ADDR = 0x36;
const uint8_t PIN_ENABLE = 7;     // TB6600 ENA+

uint32_t i2cErrors = 0;
bool fast = false, inverted = false, haveLast = false;
uint16_t zero = 0, lastRel = 0;
int32_t accum = 0;
uint32_t lastPrint = 0, lastSample = 0;
char line[16];
uint8_t len = 0;

bool readRegs(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) { i2cErrors++; Wire.clearWireTimeoutFlag(); return false; }
  if (Wire.requestFrom(ADDR, n) != n) { while (Wire.available()) Wire.read(); i2cErrors++; return false; }
  for (uint8_t i = 0; i < n; ++i) buf[i] = Wire.read();
  return true;
}

int16_t readRaw() {
  uint8_t b[2];
  if (!readRegs(0x0C, b, 2)) return -1;
  return ((uint16_t)(b[0] & 0x0F) << 8) | b[1];
}

uint16_t relative(uint16_t raw) {
  uint16_t rel = (uint16_t)(raw - zero) & 0x0FFF;
  if (inverted) rel = (uint16_t)(4096 - rel) & 0x0FFF;
  return rel;
}

void scan() {
  Serial.println(F("I2C scan:"));
  uint8_t found = 0;
  for (uint8_t a = 1; a < 127; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("  device at 0x")); Serial.print(a, HEX);
      Serial.println(a == ADDR ? F("  <- AS5600") : F(""));
      found++;
    }
  }
  if (!found) Serial.println(F("  nothing found: check SDA=D20, SCL=D21, VCC, GND"));
  else if (!Wire.getWireTimeoutFlag()) Serial.println(F("  scan done"));
  Wire.clearWireTimeoutFlag();
}

void printHelp() {
  Serial.println(F("\n=== T03 AS5600 TEST ==="));
  Serial.println(F("Turn the base by hand. h help | s scan | z zero here | d reverse direction | f plot on/off"));
  Serial.println(F("Magnet: MD=1 needed; ML=1 too far/weak; MH=1 too close/strong. AGC ideally mid-range."));
  Serial.println(F("DIR pin of the module must be tied to GND (floating = random direction)."));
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
  pinMode(PIN_ENABLE, OUTPUT); digitalWrite(PIN_ENABLE, HIGH);   // stepper off -> base turns freely
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(3000, true);
  printHelp();
  scan();
}

void loop() {
  if (readLine()) {
    switch (line[0]) {
      case 'h': printHelp(); break;
      case 's': scan(); break;
      case 'f': fast = !fast; break;
      case 'z': {
        const int16_t r = readRaw();
        if (r >= 0) { zero = r; haveLast = false; Serial.print(F("zero = raw ")); Serial.println(r); }
        break;
      }
      case 'd': inverted = !inverted; haveLast = false; Serial.print(F("direction inverted = ")); Serial.println(inverted); break;
      default: break;
    }
  }

  // Sample at 200 Hz for unwrapping (so fast hand turns are still tracked).
  if (millis() - lastSample >= 5) {
    lastSample = millis();
    const int16_t raw = readRaw();
    if (raw >= 0) {
      const uint16_t rel = relative(raw);
      if (!haveLast) { accum = rel > 2048 ? (int32_t)rel - 4096 : rel; haveLast = true; }
      else {
        int16_t d = (int16_t)rel - (int16_t)lastRel;
        if (d > 2048) d -= 4096; else if (d < -2048) d += 4096;
        accum += d;
      }
      lastRel = rel;
    }
  }

  const uint16_t period = fast ? 20 : 250;
  if (millis() - lastPrint < period) return;
  lastPrint = millis();

  const uint32_t t0 = micros();
  const int16_t raw = readRaw();
  const uint32_t readUs = micros() - t0;
  const float turnDeg = accum * 360.0f / 4096.0f;

  if (fast) {
    Serial.print(F("raw:")); Serial.print(raw);
    Serial.print(F(" angle:")); Serial.println(turnDeg, 2);
    return;
  }
  uint8_t st = 0, agc = 0, mag[2] = {0, 0};
  readRegs(0x0B, &st, 1);
  readRegs(0x1A, &agc, 1);
  readRegs(0x1B, mag, 2);

  if (raw < 0) {
    Serial.print(F("READ ERROR - I2C errors: ")); Serial.println(i2cErrors);
    return;
  }
  Serial.print(F("raw ")); Serial.print(raw);
  Serial.print(F(" | single-turn ")); Serial.print(relative(raw) * 360.0f / 4096.0f, 2);
  Serial.print(F(" deg | unwrapped ")); Serial.print(turnDeg, 2);
  Serial.print(F(" deg | MD=")); Serial.print((st >> 5) & 1);
  Serial.print(F(" ML=")); Serial.print((st >> 4) & 1);
  Serial.print(F(" MH=")); Serial.print((st >> 3) & 1);
  Serial.print(F(" | AGC ")); Serial.print(agc);
  Serial.print(F(" | mag ")); Serial.print(((uint16_t)(mag[0] & 0x0F) << 8) | mag[1]);
  Serial.print(F(" | read ")); Serial.print(readUs);
  Serial.print(F(" us | I2C err ")); Serial.println(i2cErrors);
}
