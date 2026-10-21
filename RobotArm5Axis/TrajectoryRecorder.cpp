#include "TrajectoryRecorder.h"
#include "TrajectoryCsv.h"

bool TrajectoryRecorder::writeStr(const char* s) {
  const size_t len = strlen(s);
  return file_.write(reinterpret_cast<const uint8_t*>(s), len) == len && !file_.getWriteError();
}

bool TrajectoryRecorder::start(SDManager& sd, uint16_t periodMs, uint32_t now) {
  lastError_ = nullptr;
  if (active_) { lastError_ = F("already recording"); return false; }
  if (!sd.isReady()) { lastError_ = F("SD card not available"); return false; }
  if (!sd.nextFreeName(name_)) { lastError_ = F("no free file name (TRAJ001..TRAJ999 used)"); return false; }

  file_ = SD.open(name_, FILE_WRITE);
  if (!file_) { lastError_ = F("cannot create trajectory file (card missing or full?)"); return false; }

  char hdr[32];
  snprintf(hdr, sizeof(hdr), "#ROBOT5,%u,%u\n", (unsigned)TRAJ_FORMAT_VERSION, periodMs);
  if (!writeStr(hdr) || !writeStr("t_ms,j1,j2,j3,j4,j5\n")) {
    file_.close();
    SD.remove(name_);
    lastError_ = F("cannot write file header (card full or write-protected?)");
    return false;
  }
  period_ = periodMs;
  startMs_ = now;
  nextMs_ = now;
  lastFlushMs_ = now;
  samples_ = 0;
  lastT_ = 0;
  overruns_ = 0;
  active_ = true;
  return true;
}

TrajectoryRecorder::Result TrajectoryRecorder::update(uint32_t now, const float q[NUM_JOINTS]) {
  if (!active_) return REC_OK;
  if ((int32_t)(now - nextMs_) < 0) return REC_OK;

  // Drift-free schedule. If the SD card stalled for more than one period we
  // do not try to "catch up" with fake samples; the real timestamp is stored.
  if (now - nextMs_ >= period_) { overruns_++; nextMs_ = now + period_; }
  else nextMs_ += period_;

  TrajSample s;
  s.t = now - startMs_;
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) s.q[j] = q[j];

  char line[TRAJ_LINE_MAX];
  if (TrajCsv::formatSample(line, sizeof(line), s) == 0) {
    lastError_ = F("line buffer overflow");
    abort(true);
    return REC_IO_ERROR;
  }
  if (!writeStr(line)) {
    lastError_ = F("SD write failed (card removed or full?)");
    abort(true);
    return REC_IO_ERROR;
  }
  samples_++;
  lastT_ = s.t;

  if (now - lastFlushMs_ >= SD_FLUSH_INTERVAL_MS) {
    file_.flush();
    lastFlushMs_ = now;
    if (file_.getWriteError()) {
      lastError_ = F("SD flush failed");
      abort(true);
      return REC_IO_ERROR;
    }
  }
  return (s.t >= MAX_RECORDING_MS) ? REC_LIMIT : REC_OK;
}

TrajectoryRecorder::FinishResult TrajectoryRecorder::finish(SDManager& sd) {
  if (!active_) return FIN_IO_ERROR;
  if (samples_ < 2) { abort(true); return FIN_TOO_SHORT; }

  char footer[40];
  snprintf(footer, sizeof(footer), "#END,%lu,%lu\n", (unsigned long)samples_, (unsigned long)lastT_);
  bool ok = writeStr(footer);
  file_.flush();
  ok = ok && !file_.getWriteError();
  file_.close();
  active_ = false;
  if (!ok) { SD.remove(name_); return FIN_IO_ERROR; }

  // Verify what is really on the card before declaring it the last trajectory.
  uint32_t n = 0;
  if (!sd.checkFooter(name_, &n) || n != samples_) return FIN_VERIFY_FAILED;
  if (!sd.setLast(name_)) return FIN_LAST_FAILED;
  return FIN_OK;
}

void TrajectoryRecorder::abort(bool removeFile) {
  if (!active_) return;
  file_.close();
  if (removeFile) SD.remove(name_);
  active_ = false;
}
