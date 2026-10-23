// =============================================================================
// T01_SystemCheck - one-shot wiring check of every peripheral. NOTHING MOVES:
// the TB6600 is held disabled and no servo pulses are generated.
// Run this first after wiring.
//
// Serial Monitor: 115200 baud, line ending "Newline".
// Commands: r = run the check again
// Libraries: Wire, SPI, SD, EEPROM (bundled), Keypad (Library Manager).
// =============================================================================
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <EEPROM.h>
#include <Keypad.h>

// ---- pins (same as the main firmware) ----------------------------------------
const uint8_t SERVO_PIN[4] = {10, 11, 8, 9};   // servos 1..4
const uint8_t POT_PIN[4]   = {A0, A1, A2, A3};
// true = this pot legitimately reaches 0/1023 at one end of its joint range
// (joint uses the pot up to the end of its track). Then 0/1023 is only a WARN.
const bool POT_END_AT_RAIL[4] = {false, false, false, true};
const uint8_t PIN_STEP = 5, PIN_DIR = 6, PIN_ENABLE = 7;   // TB6600 PUL+, DIR+, ENA+
const uint8_t PIN_SD_CS = 53;
const uint8_t AS5600_ADDR = 0x36;

char keys[4][4] = {{'1', '2', '3', 'A'}, {'4', '5', '6', 'B'}, {'7', '8', '9', 'C'}, {'*', '0', '#', 'D'}};
byte rowPins[4] = {22, 23, 24, 25};
byte colPins[4] = {26, 27, 28, 29};
Keypad keypad(makeKeymap(keys), rowPins, colPins, 4, 4);

uint8_t passCount, failCount, warnCount;

void result(const __FlashStringHelper* name, uint8_t level, const __FlashStringHelper* note) {
  // level: 0 = PASS, 1 = WARN, 2 = FAIL
  Serial.print(level == 0 ? F("  [PASS] ") : level == 1 ? F("  [WARN] ") : F("  [FAIL] "));
  Serial.print(name);
  if (note) { Serial.print(F(" - ")); Serial.print(note); }
  Serial.println();
  if (level == 0) passCount++; else if (level == 1) warnCount++; else failCount++;
}

void checkPots() {
  Serial.println(F("\nPotentiometers (A0..A3):"));
  for (uint8_t i = 0; i < 4; ++i) {
    long sum = 0;
    int lo = 1023, hi = 0;
    for (uint8_t s = 0; s < 32; ++s) {
      const int r = analogRead(POT_PIN[i]);
      sum += r; lo = min(lo, r); hi = max(hi, r);
      delay(1);
    }
    const int avg = (int)(sum / 32);
    Serial.print(F("  POT")); Serial.print(i + 1); Serial.print(F(" raw ")); Serial.print(avg);
    Serial.print(F(", noise p-p ")); Serial.println(hi - lo);
    if ((avg <= 2 || avg >= 1021) && POT_END_AT_RAIL[i])
      result(F("pot value"), 1, F("at 0/1023 = end of this pot's track (expected at the joint end); move the joint away to confirm it changes"));
    else if (avg <= 2 || avg >= 1021)
      result(F("pot value"), 2, F("at supply rail: pot GND/5V end not connected, wiper on an end pin, or pot at its end stop"));
    else if (hi - lo > 100)
      result(F("pot input"), 2, F("FLOATING (value jumps randomly): wiper wire open/loose or not on this pin, or pot broken"));
    else if (hi - lo > 8)
      result(F("pot noise"), 1, F("noisy: check GND, wiper contact, add 100nF wiper-GND"));
    else if ((avg < 30 || avg > 993) && !POT_END_AT_RAIL[i])
      result(F("pot value"), 1, F("near the end of the pot track: check the joint's full range with T02"));
    else
      result(F("pot value"), 0, nullptr);
  }
}

void checkEncoder() {
  Serial.println(F("\nAS5600 (I2C D20/D21):"));
  Wire.beginTransmission(AS5600_ADDR);
  const uint8_t ack = Wire.endTransmission();
  if (ack != 0) {
    result(F("AS5600 at 0x36"), 2, F("no answer: check SDA/SCL swap, VCC, GND"));
    return;
  }
  result(F("AS5600 at 0x36"), 0, nullptr);
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(0x0B);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)AS5600_ADDR, (uint8_t)3);   // STATUS, RAW ANGLE H, RAW ANGLE L
  if (Wire.available() < 3) { result(F("AS5600 read"), 2, F("short read")); return; }
  const uint8_t st = Wire.read();
  const uint16_t raw = ((uint16_t)(Wire.read() & 0x0F) << 8) | Wire.read();
  Serial.print(F("  status 0x")); Serial.print(st, HEX); Serial.print(F(", raw angle ")); Serial.println(raw);
  if (!(st & 0x20)) result(F("magnet"), 2, F("not detected (MD=0)"));
  else if (st & 0x10) result(F("magnet"), 1, F("too weak / too far (ML=1)"));
  else if (st & 0x08) result(F("magnet"), 1, F("too strong / too close (MH=1)"));
  else result(F("magnet"), 0, nullptr);
}

void checkSD() {
  Serial.println(F("\nmicroSD (SPI, CS=D53):"));
  SD.end();
  if (!SD.begin(1000000UL, PIN_SD_CS)) {   // same 1 MHz as the robot firmware
    result(F("SD init"), 2, F("no card / not FAT32 / wiring. Mega SPI = D50 MISO, D51 MOSI, D52 SCK, D53 CS (not D11-D13!). Run T05 for details"));
    return;
  }
  result(F("SD init"), 0, nullptr);
  const char* name = "SYSCHK.TMP";
  SD.remove(name);
  File f = SD.open(name, FILE_WRITE);
  if (!f) { result(F("SD write"), 2, F("cannot create file (write-protected / full?)")); return; }
  const size_t w = f.print(F("5-axis robot SD check 12345\n"));
  f.close();
  f = SD.open(name, FILE_READ);
  char buf[40] = {0};
  const int n = f ? f.read(buf, sizeof(buf) - 1) : -1;
  if (f) f.close();
  SD.remove(name);
  if (w == 28 && n == 28 && strncmp(buf, "5-axis robot SD check 12345", 27) == 0) result(F("SD write/read/verify"), 0, nullptr);
  else result(F("SD write/read/verify"), 2, F("data mismatch"));
  if (SD.exists("LAST.TXT")) Serial.println(F("  (LAST.TXT present - card already used by the robot)"));
}

void checkEEPROM() {
  Serial.println(F("\nEEPROM:"));
  uint32_t magic;
  EEPROM.get(0, magic);
  if (magic == 0x35424F52UL) result(F("robot calibration record"), 0, F("present"));
  else result(F("robot calibration record"), 1, F("not present yet (normal before first 'cal save')"));
}

void checkKeypad() {
  Serial.println(F("\nKeypad (rows D22-D25, columns D26-D29):"));
  Serial.println(F("  Press any key within 15 s ..."));
  const uint32_t t0 = millis();
  while (millis() - t0 < 15000) {
    const char k = keypad.getKey();
    if (k) {
      Serial.print(F("  got key '")); Serial.print(k); Serial.println('\'');
      result(F("keypad"), 0, F("use T04_KeypadTest to check all 16 keys"));
      return;
    }
  }
  result(F("keypad"), 1, F("no key pressed (skipped or wiring fault)"));
}

void checkOutputsSafe() {
  Serial.println(F("\nActuator outputs:"));
  Serial.println(F("  TB6600 ENA+ (D7) held HIGH = driver disabled; PUL (D5) / DIR (D6) LOW."));
  Serial.println(F("  Servo pins D10, D11, D8, D9 held LOW = no pulses (servos idle)."));
  Serial.println(F("  -> the motor shaft should turn freely by hand, servos should not move."));
  result(F("outputs in safe state"), 0, nullptr);
}

void runChecks() {
  passCount = failCount = warnCount = 0;
  Serial.println(F("\n=========== 5-AXIS ROBOT - SYSTEM CHECK ==========="));
  checkOutputsSafe();
  checkPots();
  checkEncoder();
  checkSD();
  checkEEPROM();
  checkKeypad();
  Serial.println(F("\n=========== SUMMARY ==========="));
  Serial.print(F("PASS ")); Serial.print(passCount);
  Serial.print(F("   WARN ")); Serial.print(warnCount);
  Serial.print(F("   FAIL ")); Serial.println(failCount);
  Serial.println(failCount ? F("Fix the FAIL items before continuing.") : F("Wiring looks OK."));
  Serial.println(F("Send 'r' to run again."));
}

void setup() {
  // Safe outputs first.
  pinMode(PIN_ENABLE, OUTPUT); digitalWrite(PIN_ENABLE, HIGH);
  pinMode(PIN_STEP, OUTPUT);   digitalWrite(PIN_STEP, LOW);
  pinMode(PIN_DIR, OUTPUT);    digitalWrite(PIN_DIR, LOW);
  for (uint8_t i = 0; i < 4; ++i) { pinMode(SERVO_PIN[i], OUTPUT); digitalWrite(SERVO_PIN[i], LOW); }
  pinMode(PIN_SD_CS, OUTPUT);  digitalWrite(PIN_SD_CS, HIGH);

  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(3000, true);
  keypad.setDebounceTime(20);
  delay(200);
  runChecks();
}

void loop() {
  if (Serial.available()) {
    const char c = Serial.read();
    if (c == 'r' || c == 'R') runChecks();
  }
}
