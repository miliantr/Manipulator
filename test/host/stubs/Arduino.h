// Host-side Arduino/AVR stub for the simulation harness. NOT used on the robot.
// Time advances only through sim_consume(): every stub call "costs" realistic
// time, during which the Timer3 step interrupt and the physical plant run.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <ctype.h>
#include <string>
#include <vector>
#include <map>
#include <deque>
#include <functional>
#include <algorithm>
#include <random>

typedef uint8_t byte;
typedef bool boolean;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define DEC 10
#define HEX 16
#define A0 54
#define A1 55
#define A2 56
#define A3 57

#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
#define _BV(b) (1u << (b))

class __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper*>(s))

// ---- simulation time -------------------------------------------------------
extern uint64_t g_simUs;
void sim_consume(uint32_t us);

uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
void delayMicroseconds(unsigned int us);
int analogRead(uint8_t pin);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);

char* dtostrf(double v, signed char width, unsigned char prec, char* buf);
char* ultoa(unsigned long v, char* buf, int radix);
char* sim_strtok_r(char* s, const char* delim, char** save);
#define strtok_r sim_strtok_r

// ---- AVR registers / interrupts ----------------------------------------------
struct SimSREG {
  operator uint8_t() const;
  SimSREG& operator=(uint8_t v);
};
extern SimSREG SREG;
void cli();
void sei();
extern volatile uint8_t TCCR3A, TCCR3B, TIFR3, TIMSK3;
extern volatile uint16_t TCNT3, ICR3;
#define WGM33 4
#define WGM32 3
#define CS31 1
#define CS30 0
#define ICF3 5
#define ICIE3 5
#define ISR(vec) void vec(void)
void sim_delay_cycles(unsigned long n);
#define __builtin_avr_delay_cycles(n) sim_delay_cycles(n)
#ifndef F_CPU
#define F_CPU 16000000UL
#endif
uint8_t digitalPinToPort(uint8_t pin);
uint8_t digitalPinToBitMask(uint8_t pin);
volatile uint8_t* portOutputRegister(uint8_t port);

// ---- Print / Serial ------------------------------------------------------------
class Print {
public:
  virtual ~Print() {}
  virtual size_t write(uint8_t c) = 0;
  virtual size_t write(const uint8_t* b, size_t n) {
    size_t k = 0;
    while (n--) k += write(*b++);
    return k;
  }
  size_t write(const char* s) { return write(reinterpret_cast<const uint8_t*>(s), strlen(s)); }
  int getWriteError() { return err_; }
  void setWriteError(int e = 1) { err_ = e; }
  void clearWriteError() { err_ = 0; }

  size_t print(const char* s) { return write(s); }
  size_t print(char* s) { return write(s); }
  size_t print(const __FlashStringHelper* s) { return write(reinterpret_cast<const char*>(s)); }
  size_t print(const std::string& s) { return write(s.c_str()); }
  size_t print(char c) { return write((uint8_t)c); }
  size_t print(unsigned char v, int base = DEC) { return print((unsigned long)v, base); }
  size_t print(int v, int base = DEC) { return print((long)v, base); }
  size_t print(unsigned int v, int base = DEC) { return print((unsigned long)v, base); }
  size_t print(long v, int base = DEC) {
    if (base == DEC) { char b[24]; snprintf(b, sizeof(b), "%ld", v); return write(b); }
    return print((unsigned long)v, base);
  }
  size_t print(unsigned long v, int base = DEC) {
    char b[40];
    snprintf(b, sizeof(b), base == HEX ? "%lX" : "%lu", v);
    return write(b);
  }
  size_t print(unsigned long long v, int base = DEC) { return print((unsigned long)v, base); }
  size_t print(double v, int digits = 2) {
    char b[64];
    snprintf(b, sizeof(b), "%.*f", digits, v);
    return write(b);
  }
  size_t println() { return write("\r\n"); }
  template <typename T> size_t println(T v) { size_t n = print(v); return n + println(); }
  template <typename T> size_t println(T v, int b) { size_t n = print(v, b); return n + println(); }

private:
  int err_ = 0;
};

class HardwareSerial : public Print {
public:
  void begin(unsigned long) {}
  int available() { return (int)in.size(); }
  int read() {
    if (in.empty()) return -1;
    const int c = (uint8_t)in.front();
    in.pop_front();
    return c;
  }
  size_t write(uint8_t c) override;
  using Print::write;
  std::deque<char> in;
};
extern HardwareSerial Serial;
