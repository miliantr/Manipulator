// =============================================================================
// KeypadController - 4x4 matrix keypad (rows D22..D25, columns D26..D29).
// The Keypad library header is included ONLY in KeypadController.cpp: it
// defines global names (enumerator IDLE, macros OPEN/CLOSED/NO_KEY ...) that
// would otherwise leak into every other translation unit.
// =============================================================================
#ifndef KEYPAD_CONTROLLER_H
#define KEYPAD_CONTROLLER_H

#include <Arduino.h>

class KeypadController {
public:
  void begin();
  char getKey();   // non-blocking, debounced; 0 when no new key press
};

#endif
