// =============================================================================
// T06_EEPROMCheck - inspects the robot's calibration record and tests EEPROM.
//
//  s  show the calibration record header (magic, version, size, flags) and
//     which calibration steps are marked done
//  d  hex dump of the first 64 bytes
//  t  non-destructive cell test on the LAST 16 bytes (outside the calibration
//     record): save, write 0x55/0xAA patterns, verify, restore
//  h  help
// This sketch never modifies the calibration record itself.
//
// Serial Monitor: 115200 baud, line ending "Newline".
// =============================================================================
#include <EEPROM.h>

const uint32_t CAL_MAGIC = 0x35424F52UL;   // "ROB5" (main firmware)
const uint8_t PIN_ENABLE = 7;     // TB6600 ENA+

void showRecord() {
  uint32_t magic;
  uint16_t version, size, flags, period;
  EEPROM.get(0, magic);
  EEPROM.get(4, version);
  EEPROM.get(6, size);
  EEPROM.get(8, flags);
  EEPROM.get(10, period);
  Serial.println(F("\n--- calibration record (address 0) ---"));
  Serial.print(F("EEPROM size: ")); Serial.print(EEPROM.length()); Serial.println(F(" bytes"));
  if (magic != CAL_MAGIC) {
    Serial.print(F("magic 0x")); Serial.print(magic, HEX);
    Serial.println(F(" -> NO robot calibration stored (normal before the first 'cal save')."));
    return;
  }
  Serial.print(F("magic OK, version ")); Serial.print(version);
  Serial.print(F(", record size ")); Serial.print(size);
  Serial.print(F(" B, sample period ")); Serial.print(period); Serial.println(F(" ms"));
  Serial.print(F("flags 0x")); Serial.println(flags, HEX);
  for (uint8_t i = 0; i < 4; ++i) {
    Serial.print(F("  POT")); Serial.print(i + 1); Serial.print(F(" calibrated: ")); Serial.print((flags >> i) & 1 ? F("yes") : F("NO"));
    Serial.print(F("   servo")); Serial.print(i + 1); Serial.print(F(" neutral: ")); Serial.print((flags >> (4 + i)) & 1 ? F("yes") : F("NO"));
    Serial.print(F("   J")); Serial.print(i + 1); Serial.print(F(" limits: ")); Serial.println((flags >> (10 + i)) & 1 ? F("yes") : F("NO"));
  }
  Serial.print(F("  AS5600 zero: ")); Serial.println((flags >> 8) & 1 ? F("yes") : F("NO"));
  Serial.print(F("  stepper spr/micro: ")); Serial.println((flags >> 9) & 1 ? F("yes") : F("NO"));
  Serial.print(F("  J5 limits: ")); Serial.println((flags >> 14) & 1 ? F("yes") : F("NO"));
  Serial.println(F("(CRC is checked by the main firmware at boot.)"));
}

// Recording medium (keypad B) at 480 and the EEPROM trajectory header at 512.
void showTrajectory() {
  Serial.println(F("\n--- recording medium + EEPROM trajectory ---"));
  const uint8_t magic = EEPROM.read(480), medium = EEPROM.read(481), check = EEPROM.read(482);
  Serial.print(F("medium (key B): "));
  if (magic == 0xB5 && check == (uint8_t)~medium) Serial.println(medium == 1 ? F("Arduino EEPROM") : F("SD card"));
  else Serial.println(F("not set (SD card)"));
  uint32_t tmagic;
  uint16_t period, count;
  EEPROM.get(512, tmagic);
  EEPROM.get(518, period);
  EEPROM.get(520, count);
  if (tmagic != 0x454A5254UL) { Serial.println(F("EEPROM trajectory: none")); return; }
  Serial.print(F("EEPROM trajectory: ")); Serial.print(count); Serial.print(F(" samples @ "));
  Serial.print(period); Serial.print(F(" ms = ")); Serial.print((count - 1) * (uint32_t)period / 1000.0f, 2);
  Serial.println(F(" s (checksum verified by the main firmware before playback)"));
}

void dump() {
  Serial.println(F("\n--- first 64 bytes ---"));
  char buf[8];
  for (int a = 0; a < 64; ++a) {
    if (a % 16 == 0) { snprintf(buf, sizeof(buf), "%04X: ", a); Serial.print(buf); }
    snprintf(buf, sizeof(buf), "%02X ", EEPROM.read(a));
    Serial.print(buf);
    if (a % 16 == 15) Serial.println();
  }
}

void cellTest() {
  Serial.println(F("\n--- cell test on the last 16 bytes ---"));
  const int base = EEPROM.length() - 16;
  uint8_t saved[16];
  for (uint8_t i = 0; i < 16; ++i) saved[i] = EEPROM.read(base + i);
  uint8_t errors = 0;
  const uint8_t patterns[2] = {0x55, 0xAA};
  for (uint8_t p = 0; p < 2; ++p) {
    for (uint8_t i = 0; i < 16; ++i) EEPROM.update(base + i, patterns[p] ^ i);
    for (uint8_t i = 0; i < 16; ++i) if (EEPROM.read(base + i) != (uint8_t)(patterns[p] ^ i)) errors++;
  }
  for (uint8_t i = 0; i < 16; ++i) EEPROM.update(base + i, saved[i]);
  for (uint8_t i = 0; i < 16; ++i) if (EEPROM.read(base + i) != saved[i]) errors++;
  Serial.print(F("errors: ")); Serial.println(errors);
  Serial.println(errors ? F("RESULT: FAIL") : F("RESULT: PASS (original contents restored)"));
}

void printHelp() {
  Serial.println(F("\n=== T06 EEPROM CHECK ==="));
  Serial.println(F("s show calibration record | d dump | t cell test (last 16 bytes) | h help"));
}

void setup() {
  pinMode(PIN_ENABLE, OUTPUT); digitalWrite(PIN_ENABLE, HIGH);   // stepper off
  Serial.begin(115200);
  printHelp();
  showRecord();
  showTrajectory();
}

void loop() {
  if (!Serial.available()) return;
  switch (Serial.read()) {
    case 's': showRecord(); showTrajectory(); break;
    case 'd': dump(); break;
    case 't': cellTest(); break;
    case 'h': printHelp(); break;
    default: break;
  }
}
