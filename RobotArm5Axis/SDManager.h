// =============================================================================
// SDManager - microSD card on hardware SPI (CS = D53).
//  * trajectory file naming  TRAJ001.CSV .. TRAJ999.CSV (8.3 names)
//  * LAST.TXT = name of the newest *verified* trajectory
//  * trajectory integrity check via the "#END,<count>,<ms>" footer
//  * recovery of LAST.TXT by scanning for the newest valid file
// =============================================================================
#ifndef SD_MANAGER_H
#define SD_MANAGER_H

#include <Arduino.h>
#include <SD.h>

class SDManager {
public:
  bool begin();
  bool reinit();
  bool isReady() const { return ready_; }
  void markFailed() { ready_ = false; }    // force re-init before the next file operation

  bool hasLast() const { return last_[0] != 0; }
  const char* lastName() const { return last_; }
  bool loadLast();                                    // LAST.TXT, else recovery scan
  bool setLast(const char* name);                     // rewrite + verify LAST.TXT
  bool nextFreeName(char* out);                       // out: >= 13 bytes
  bool checkFooter(const char* name, uint32_t* samples);
  void list(Print& out);

  static bool isTrajectoryName(const char* name, uint16_t* index);
  static void makeName(uint16_t index, char* out);

private:
  bool readLastFile(char* out, uint8_t size);
  bool recoverLast();

  bool ready_ = false;
  char last_[13] = {0};
};

#endif
