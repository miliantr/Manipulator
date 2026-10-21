#include "KeypadController.h"
#include <Keypad.h>
#include "Config.h"

namespace {
const byte KP_ROWS = 4;
const byte KP_COLS = 4;
char keymap[KP_ROWS][KP_COLS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};
// Keypad keeps pointers to these arrays, so they must be non-const and static.
byte rowPins[KP_ROWS] = {PIN_KEYPAD_ROWS[0], PIN_KEYPAD_ROWS[1], PIN_KEYPAD_ROWS[2], PIN_KEYPAD_ROWS[3]};
byte colPins[KP_COLS] = {PIN_KEYPAD_COLS[0], PIN_KEYPAD_COLS[1], PIN_KEYPAD_COLS[2], PIN_KEYPAD_COLS[3]};
Keypad keypad(makeKeymap(keymap), rowPins, colPins, KP_ROWS, KP_COLS);
}

void KeypadController::begin() {
  keypad.setDebounceTime(20);
  keypad.setHoldTime(1000);
}

char KeypadController::getKey() {
  const char k = keypad.getKey();   // scans at most once per debounce period
  return k == NO_KEY ? 0 : k;
}
