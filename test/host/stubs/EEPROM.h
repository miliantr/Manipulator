// EEPROM stub with ATmega2560 timing: programming a byte takes ~3.4 ms and
// runs in the background; read/write wait for a write still in progress
// (like avr-libc), eeprom_is_ready() reports the EEPE state.
#pragma once
#include "Arduino.h"

struct EEPROMClass {
  uint8_t mem[4096];
  uint32_t byteWrites = 0;
  uint64_t busyUntilUs = 0;

  EEPROMClass() { memset(mem, 0xFF, sizeof(mem)); }
  void waitReady() { if (g_simUs < busyUntilUs) sim_consume((uint32_t)(busyUntilUs - g_simUs)); }
  uint8_t read(int a) { waitReady(); sim_consume(1); return mem[a]; }
  void write(int a, uint8_t v) { waitReady(); mem[a] = v; byteWrites++; busyUntilUs = g_simUs + 3400; }
  void update(int a, uint8_t v) { if (read(a) != v) write(a, v); }
  uint16_t length() const { return sizeof(mem); }
  template <typename T> T& get(int addr, T& t) {
    waitReady();
    sim_consume(sizeof(T));
    memcpy(&t, mem + addr, sizeof(T));
    return t;
  }
  template <typename T> const T& put(int addr, const T& t) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&t);
    for (size_t i = 0; i < sizeof(T); ++i) update(addr + (int)i, p[i]);   // update() semantics, blocking
    return t;
  }
};
extern EEPROMClass EEPROM;
// Polling EECR costs a few cycles, so time advances while firmware polls.
inline bool eeprom_is_ready() { sim_consume(1); return g_simUs >= EEPROM.busyUntilUs; }
