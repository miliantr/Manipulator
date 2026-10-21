// Wire stub with a simulated AS5600 at 0x36 (registers come from the plant).
#pragma once
#include "Arduino.h"

class TwoWire {
public:
  void begin() {}
  void setClock(uint32_t) {}
  void setWireTimeout(uint32_t, bool) {}
  bool getWireTimeoutFlag() { return false; }
  void clearWireTimeoutFlag() {}
  void beginTransmission(uint8_t addr) { addr_ = addr; txLen_ = 0; }
  size_t write(uint8_t b) { if (txLen_ < sizeof(tx_)) tx_[txLen_++] = b; return 1; }
  uint8_t endTransmission(bool stop = true);
  uint8_t requestFrom(uint8_t addr, uint8_t n);
  int available() { return (int)(rxLen_ - rxPos_); }
  int read() { return rxPos_ < rxLen_ ? rx_[rxPos_++] : -1; }

private:
  uint8_t addr_ = 0, reg_ = 0;
  uint8_t tx_[8];
  uint8_t txLen_ = 0;
  uint8_t rx_[8];
  uint8_t rxLen_ = 0, rxPos_ = 0;
};
extern TwoWire Wire;
