// Keypad stub. Deliberately declares the same global enumerator IDLE as the
// real library, to prove the firmware isolates it.
// Two input paths:
//   g_keyQueue : one-shot key presses for getKey() (firmware harness)
//   g_keyDown  : the key physically held right now (sketch harness); drives
//                both getKey() edges and the getKeys() PRESSED/HOLD/RELEASED list
#pragma once
#include "Arduino.h"

typedef enum { IDLE, PRESSED, HOLD, RELEASED } KeyState;
#define NO_KEY '\0'
#define OPEN LOW
#define CLOSED HIGH
#define LIST_MAX 10
#define makeKeymap(x) ((char*)x)

extern std::deque<char> g_keyQueue;
extern char g_keyDown;

struct Key {
  char kchar = NO_KEY;
  int kcode = -1;
  KeyState kstate = IDLE;
  bool stateChanged = false;
};

class Keypad {
public:
  Key key[LIST_MAX];

  Keypad(char*, byte*, byte*, byte, byte) {}
  void setDebounceTime(unsigned) {}
  void setHoldTime(unsigned ms) { holdMs_ = ms; }

  char getKey() {
    sim_consume(30);
    if (!g_keyQueue.empty()) {
      const char k = g_keyQueue.front();
      g_keyQueue.pop_front();
      return k;
    }
    const char k = g_keyDown;
    const bool newPress = k && k != lastDown_;
    lastDown_ = k;
    return newPress ? k : NO_KEY;
  }

  bool getKeys() {
    sim_consume(30);
    for (auto& x : key) x.stateChanged = false;
    Key& s = key[0];
    const char k = g_keyDown;
    const bool down = (s.kstate == PRESSED || s.kstate == HOLD);
    if (down && k != s.kchar) {                 // released (or a different key)
      s.kstate = RELEASED;
    } else if (!down && s.kstate == RELEASED) { // library: RELEASED -> IDLE on next scan
      s.kstate = IDLE;
      s.kchar = NO_KEY;
    } else if (!down && k) {
      s.kchar = k;
      s.kstate = PRESSED;
      pressMs_ = millis();
    } else if (s.kstate == PRESSED && millis() - pressMs_ >= holdMs_) {
      s.kstate = HOLD;
    } else {
      return false;
    }
    s.stateChanged = true;
    return true;
  }

private:
  char lastDown_ = 0;
  unsigned holdMs_ = 1000;
  uint32_t pressMs_ = 0;
};
