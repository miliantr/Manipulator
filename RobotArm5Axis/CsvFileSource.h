// =============================================================================
// CsvFileSource - trajectory stored as /TRAJnnn.CSV on the SD card
// (format: TrajectoryCsv.h). Validation parses every line once: header,
// columns, samples (numeric, monotonic time, bounded gaps) and the #END footer.
// =============================================================================
#ifndef CSV_FILE_SOURCE_H
#define CSV_FILE_SOURCE_H

#include <Arduino.h>
#include <SD.h>
#include "TrajectorySource.h"

class CsvFileSource : public TrajectorySource {
public:
  void setFile(const char* name);
  bool open() override;
  Check validateStep(Stats& st, const float* qMin, const float* qMax) override;
  bool rewind() override;
  Next next(TrajSample& s) override;
  void close() override;
  const char* name() const override { return name_; }
  uint32_t position() const override { return line_; }

private:
  File file_;
  char name_[13] = {0};
  uint32_t line_ = 0;
  uint32_t footerCount_ = 0;
  bool headerSeen_ = false;
  bool columnsSeen_ = false;
  bool footerSeen_ = false;
};

#endif
