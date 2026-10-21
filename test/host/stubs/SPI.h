// SPI stub: a simulated SD card answers CMD0 when selected (CS = D53 low).
#pragma once
#include "Arduino.h"

#define MSBFIRST 1
#define SPI_MODE0 0x00
struct SPISettings {
  SPISettings(uint32_t = 4000000, uint8_t = MSBFIRST, uint8_t = SPI_MODE0) {}
};
extern bool g_spiLoopback;           // jumper D51 -> D50 fitted
uint8_t sim_spi_transfer(uint8_t b);
class SPIClass {
public:
  void begin() {}
  void end() {}
  void beginTransaction(const SPISettings&) {}
  void endTransaction() {}
  uint8_t transfer(uint8_t b) { return sim_spi_transfer(b); }
};
extern SPIClass SPI;
