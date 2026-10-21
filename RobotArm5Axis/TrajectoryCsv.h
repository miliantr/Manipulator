// =============================================================================
// TrajectoryCsv - the on-card trajectory format (see docs, "SD file format").
//
//   #ROBOT5,<formatVersion>,<samplePeriodMs>
//   t_ms,j1,j2,j3,j4,j5
//   0,90.20,45.10,120.30,88.70,10.50
//   20,91.00,45.40,120.80,88.90,11.10
//   ...
//   #END,<sampleCount>,<lastTimeMs>
//
// Lines are parsed in place from a fixed buffer (no String, no heap).
// =============================================================================
#ifndef TRAJECTORY_CSV_H
#define TRAJECTORY_CSV_H

#include <Arduino.h>
#include <SD.h>
#include "Config.h"

struct TrajSample {
  uint32_t t;               // ms since start of recording
  float q[NUM_JOINTS];      // actual joint angles (deg), Joint 1..5
};

namespace TrajCsv {

enum LineType : uint8_t { LT_SAMPLE, LT_HEADER, LT_COLUMNS, LT_FOOTER, LT_COMMENT, LT_EMPTY, LT_MALFORMED };
enum ReadResult : uint8_t { RD_OK, RD_EOF, RD_TOO_LONG, RD_IO_ERROR };

struct LineInfo {
  uint32_t headerVersion;
  uint32_t headerPeriod;
  uint32_t footerSamples;
  uint32_t footerDuration;
};

// Reads one line (without CR/LF) into buf. Never writes beyond size bytes.
ReadResult readLine(File& f, char* buf, uint8_t size);
LineType parseLine(const char* line, TrajSample& s, LineInfo& info);
uint8_t formatSample(char* buf, uint8_t size, const TrajSample& s); // length, 0 on overflow

} // namespace TrajCsv

#endif
