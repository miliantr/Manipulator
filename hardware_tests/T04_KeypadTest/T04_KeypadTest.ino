// =============================================================================
// T04_KeypadTest - 4x4 matrix keypad (rows D22-D25, columns D26-D29).
//
// Prints every key event (PRESSED / HOLD / RELEASED) with its row and column
// and ticks off a checklist until all 16 keys have been seen.
//   * a key that never appears   -> its row or column wire is open
//   * a whole row/column missing -> that row/column wire (or pin) is wrong
//   * wrong character printed    -> rows and columns swapped or reversed
//   * key HOLD without pressing  -> short between that row and column
//
// Serial Monitor: 115200 baud, line ending "Newline".  Commands: r reset, h help
// Library: Keypad (Mark Stanley, Alexander Brevig) - Library Manager.
// =============================================================================
#include <Keypad.h>

const byte ROWS = 4, COLS = 4;
char keys[ROWS][COLS] = {{'1', '2', '3', 'A'}, {'4', '5', '6', 'B'}, {'7', '8', '9', 'C'}, {'*', '0', '#', 'D'}};
byte rowPins[ROWS] = {22, 23, 24, 25};
byte colPins[COLS] = {26, 27, 28, 29};
Keypad keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

bool seen[ROWS][COLS];
uint8_t seenCount = 0;
const uint8_t PIN_ENABLE = 7;     // TB6600 ENA+

const __FlashStringHelper* meaning(char k) {
  switch (k) {
    case '1': return F("start teaching");
    case '2': return F("stop teaching / save");
    case '3': return F("playback last trajectory");
    case '#': return F("STOP");
    case '*': return F("cancel / reset error");
    case 'A': return F("status");
    case 'B': return F("recording medium SD card / Arduino EEPROM");
    default:  return F("-");
  }
}

void printChecklist() {
  Serial.println(F("Checklist ([x] = seen):"));
  for (byte r = 0; r < ROWS; ++r) {
    Serial.print(F("  R")); Serial.print(r + 1); Serial.print(F(" (D")); Serial.print(rowPins[r]); Serial.print(F(")  "));
    for (byte c = 0; c < COLS; ++c) {
      Serial.print(seen[r][c] ? '[' : ' '); Serial.print(keys[r][c]); Serial.print(seen[r][c] ? ']' : ' '); Serial.print(' ');
    }
    Serial.println();
  }
  Serial.println(F("         C1  C2  C3  C4   (D26 D27 D28 D29)"));
}

void resetChecklist() {
  memset(seen, 0, sizeof(seen));
  seenCount = 0;
  Serial.println(F("\n=== T04 KEYPAD TEST === press every key once (r reset, h help)"));
  printChecklist();
}

bool findKey(char k, byte& row, byte& col) {
  for (row = 0; row < ROWS; ++row)
    for (col = 0; col < COLS; ++col)
      if (keys[row][col] == k) return true;
  return false;
}

void setup() {
  pinMode(PIN_ENABLE, OUTPUT); digitalWrite(PIN_ENABLE, HIGH);   // stepper off
  Serial.begin(115200);
  keypad.setDebounceTime(20);
  keypad.setHoldTime(1500);
  resetChecklist();
}

void loop() {
  if (Serial.available()) {
    const char c = Serial.read();
    if (c == 'r') resetChecklist();
    else if (c == 'h') printChecklist();
  }

  if (!keypad.getKeys()) return;
  for (byte i = 0; i < LIST_MAX; ++i) {
    if (!keypad.key[i].stateChanged) continue;
    const char k = keypad.key[i].kchar;
    const KeyState s = keypad.key[i].kstate;
    if (s == IDLE) continue;
    byte r, c;
    if (!findKey(k, r, c)) continue;

    Serial.print(F("Key '")); Serial.print(k); Serial.print(F("'  R")); Serial.print(r + 1);
    Serial.print(F(" C")); Serial.print(c + 1); Serial.print(F("  "));
    switch (s) {
      case PRESSED:  Serial.print(F("PRESSED ")); break;
      case HOLD:     Serial.print(F("HOLD    ")); break;
      case RELEASED: Serial.print(F("RELEASED")); break;
      default: break;
    }
    Serial.print(F("  robot function: ")); Serial.println(meaning(k));
    if (s == HOLD) Serial.println(F("  (if you are NOT holding this key: row/column short!)"));

    if (s == PRESSED && !seen[r][c]) {
      seen[r][c] = true;
      seenCount++;
      Serial.print(F("  progress ")); Serial.print(seenCount); Serial.println(F("/16"));
      if (seenCount == 16) {
        printChecklist();
        Serial.println(F("*** ALL 16 KEYS OK ***"));
      }
    }
  }
}
