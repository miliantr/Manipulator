// =============================================================================
// TrajectoryRecorder - streams ACTUAL joint angles to a new CSV file while the
// operator moves the arm by hand. Non-blocking, drift-free schedule
// (next += period), one line per sample, checked writes, periodic flush.
// Nothing is buffered in SRAM beyond one text line (+ the SD block cache).
// =============================================================================
#ifndef TRAJECTORY_RECORDER_H
#define TRAJECTORY_RECORDER_H

#include <Arduino.h>
#include <SD.h>
#include "Config.h"
#include "SDManager.h"

class TrajectoryRecorder {
public:
  enum Result : uint8_t { REC_OK, REC_IO_ERROR, REC_LIMIT };
  enum FinishResult : uint8_t { FIN_OK, FIN_TOO_SHORT, FIN_IO_ERROR, FIN_VERIFY_FAILED, FIN_LAST_FAILED };

  bool start(SDManager& sd, uint16_t periodMs, uint32_t now);
  Result update(uint32_t now, const float q[NUM_JOINTS]);
  FinishResult finish(SDManager& sd);
  void abort(bool removeFile);

  bool isActive() const { return active_; }
  const char* fileName() const { return name_; }
  uint32_t samples() const { return samples_; }
  uint16_t overruns() const { return overruns_; }
  uint32_t elapsedMs() const { return lastT_; }
  const __FlashStringHelper* lastError() const { return lastError_; }

private:
  bool writeStr(const char* s);

  File file_;
  char name_[13] = {0};
  bool active_ = false;
  uint16_t period_ = DEFAULT_SAMPLE_PERIOD_MS;
  uint32_t startMs_ = 0;
  uint32_t nextMs_ = 0;
  uint32_t lastFlushMs_ = 0;
  uint32_t samples_ = 0;
  uint32_t lastT_ = 0;
  uint16_t overruns_ = 0;
  const __FlashStringHelper* lastError_ = nullptr;
};

#endif
