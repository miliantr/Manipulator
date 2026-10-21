// =============================================================================
// TrajectorySource - a stored trajectory that the TrajectoryPlayer can validate
// completely before any motion and then stream sample by sample.
// Implementations: CsvFileSource (SD card), EepromTrajectory (internal EEPROM).
// =============================================================================
#ifndef TRAJECTORY_SOURCE_H
#define TRAJECTORY_SOURCE_H

#include <Arduino.h>
#include "Types.h"
#include "TrajectoryCsv.h"

class TrajectorySource {
public:
  enum Next : uint8_t { NX_SAMPLE, NX_END, NX_CORRUPT, NX_IO };
  enum Check : uint8_t { CHK_BUSY, CHK_OK, CHK_FAIL };
  struct Stats {
    uint32_t count;     // samples
    uint32_t lastT;     // timestamp of the last sample (ms)
    uint32_t clamped;   // samples with a joint outside its limits
  };

  virtual bool open() = 0;                    // false: see failCode()/failReason()
  // Time-sliced full check; CHK_OK once the whole trajectory is known to be good.
  virtual Check validateStep(Stats& st, const float* qMin, const float* qMax) = 0;
  virtual bool rewind() = 0;                  // position before the first sample
  virtual Next next(TrajSample& s) = 0;
  virtual void close() = 0;
  virtual const char* name() const = 0;
  virtual uint32_t position() const = 0;      // line / sample number for messages

  FaultCode failCode() const { return failCode_; }
  const __FlashStringHelper* failReason() const { return failReason_; }

protected:
  ~TrajectorySource() {}
  Check fail(FaultCode c, const __FlashStringHelper* why) { failCode_ = c; failReason_ = why; return CHK_FAIL; }
  void clearFail() { failCode_ = FAULT_NONE; failReason_ = nullptr; }
  static bool outsideLimits(const TrajSample& s, const float* qMin, const float* qMax) {
    for (uint8_t j = 0; j < NUM_JOINTS; ++j) if (s.q[j] < qMin[j] || s.q[j] > qMax[j]) return true;
    return false;
  }

  FaultCode failCode_ = FAULT_NONE;
  const __FlashStringHelper* failReason_ = nullptr;
};

#endif
