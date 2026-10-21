// SD stub: in-memory FAT-like root directory with realistic latency, card
// removal and write-failure injection.
#pragma once
#include "Arduino.h"

#define FILE_READ 0x01
#define FILE_WRITE 0x13

struct SimFs {
  std::map<std::string, std::string> files;
  bool present = true;
  long writeBudget = -1;     // bytes until writes fail (-1 = unlimited)
  double spikeProb = 0.02;   // probability of a long busy period per block write
  uint32_t spikeUs = 60000;
  bool initFails = false;   // card answers CMD0 but never finishes init (weak supply)
};
extern SimFs g_fs;

class File : public Print {
public:
  File() {}
  File(const std::string& name, uint8_t mode, bool dir) : name_(name), open_(true), dir_(dir), mode_(mode) {
    if (!dir && (mode & 0x02)) pos_ = (uint32_t)g_fs.files[name_].size();
  }
  explicit operator bool() const { return open_; }
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t* b, size_t n) override;
  using Print::write;
  int read();
  int read(void* buf, uint16_t n);
  int available();
  bool seek(uint32_t p);
  uint32_t position() const { return pos_; }
  uint32_t size() const;
  void flush();
  void close() { open_ = false; }
  const char* name() const { return name_.c_str(); }
  bool isDirectory() const { return dir_; }
  File openNextFile();

private:
  std::string name_;
  bool open_ = false;
  bool dir_ = false;
  uint8_t mode_ = 0;
  uint32_t pos_ = 0;
  size_t dirIdx_ = 0;
};

// Low-level card / volume info (as used by the CardInfo example).
#define SPI_FULL_SPEED 0
#define SPI_HALF_SPEED 1
#define SPI_QUARTER_SPEED 2
#define SD_CARD_TYPE_SD1 1
#define SD_CARD_TYPE_SD2 2
#define SD_CARD_TYPE_SDHC 3
class Sd2Card {
public:
  bool init(uint8_t = SPI_FULL_SPEED, uint8_t = 53) {
    sim_consume(g_fs.present ? 20000 : 400000);
    err_ = !g_fs.present ? 0x01 : (g_fs.initFails ? 0x08 : 0x00);
    return err_ == 0;
  }
  uint8_t type() const { return SD_CARD_TYPE_SDHC; }
  uint8_t errorCode() const { return err_; }
  uint8_t errorData() const { return err_ == 0x01 ? 0xFF : 0x01; }
private:
  uint8_t err_ = 0;
};
class SdVolume {
public:
  bool init(Sd2Card&) { return g_fs.present; }
  uint8_t fatType() const { return 32; }
  uint8_t blocksPerCluster() const { return 64; }
  uint32_t clusterCount() const { return 486192; }   // ~15.9 GB
};

class SDClass {
public:
  bool begin(uint8_t cs = 53);
  bool begin(uint32_t clockHz, uint8_t cs) { lastClockHz = clockHz; return begin(cs); }
  uint32_t lastClockHz = 4000000;
  void end() {}
  File open(const char* path, uint8_t mode = FILE_READ);
  bool exists(const char* path);
  bool remove(const char* path);
};
extern SDClass SD;
