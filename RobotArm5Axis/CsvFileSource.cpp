#include "CsvFileSource.h"

void CsvFileSource::setFile(const char* name) {
  strncpy(name_, name, sizeof(name_) - 1);
  name_[sizeof(name_) - 1] = 0;
}

bool CsvFileSource::open() {
  close();
  clearFail();
  line_ = footerCount_ = 0;
  headerSeen_ = columnsSeen_ = footerSeen_ = false;
  file_ = SD.open(name_, FILE_READ);
  if (!file_) { fail(FAULT_SD_READ, F("cannot open trajectory file")); return false; }
  return true;
}

void CsvFileSource::close() {
  if (file_) file_.close();
}

bool CsvFileSource::rewind() {
  line_ = 0;
  return file_.seek(0);
}

TrajectorySource::Check CsvFileSource::validateStep(Stats& st, const float* qMin, const float* qMax) {
  const uint32_t t0 = micros();
  char buf[TRAJ_LINE_MAX];
  TrajSample s;
  TrajCsv::LineInfo info;

  while (micros() - t0 < PLAY_VALIDATE_BUDGET_US) {
    const TrajCsv::ReadResult r = TrajCsv::readLine(file_, buf, sizeof(buf));
    if (r == TrajCsv::RD_IO_ERROR) return fail(FAULT_SD_READ, F("read error while validating"));
    if (r == TrajCsv::RD_EOF) {
      if (!footerSeen_) return fail(FAULT_TRAJ_CORRUPT, F("missing #END footer (incomplete recording)"));
      if (footerCount_ != st.count) return fail(FAULT_TRAJ_CORRUPT, F("sample count does not match footer"));
      if (st.count < 2) return fail(FAULT_TRAJ_CORRUPT, F("fewer than 2 samples"));
      return CHK_OK;
    }
    line_++;
    if (r == TrajCsv::RD_TOO_LONG) return fail(FAULT_TRAJ_CORRUPT, F("line too long"));

    const TrajCsv::LineType lt = TrajCsv::parseLine(buf, s, info);
    if (footerSeen_ && lt != TrajCsv::LT_EMPTY) return fail(FAULT_TRAJ_CORRUPT, F("data after #END footer"));
    switch (lt) {
      case TrajCsv::LT_HEADER:
        if (line_ != 1 || info.headerVersion != TRAJ_FORMAT_VERSION) return fail(FAULT_TRAJ_CORRUPT, F("bad header"));
        headerSeen_ = true;
        break;
      case TrajCsv::LT_COLUMNS:
        if (!headerSeen_ || columnsSeen_) return fail(FAULT_TRAJ_CORRUPT, F("unexpected column line"));
        columnsSeen_ = true;
        break;
      case TrajCsv::LT_SAMPLE:
        if (!columnsSeen_) return fail(FAULT_TRAJ_CORRUPT, F("sample before header"));
        if (st.count == 0 ? (s.t > TRAJ_MAX_GAP_MS) : (s.t <= st.lastT || s.t - st.lastT > TRAJ_MAX_GAP_MS))
          return fail(FAULT_TRAJ_CORRUPT, F("non-monotonic or gapped timestamp"));
        if (outsideLimits(s, qMin, qMax)) st.clamped++;
        st.lastT = s.t;
        st.count++;
        break;
      case TrajCsv::LT_FOOTER:
        footerSeen_ = true;
        footerCount_ = info.footerSamples;
        break;
      case TrajCsv::LT_EMPTY:
      case TrajCsv::LT_COMMENT:
        break;
      default:
        return fail(FAULT_TRAJ_CORRUPT, F("malformed CSV line"));
    }
  }
  return CHK_BUSY;
}

TrajectorySource::Next CsvFileSource::next(TrajSample& s) {
  char buf[TRAJ_LINE_MAX];
  TrajCsv::LineInfo info;
  for (;;) {
    const TrajCsv::ReadResult r = TrajCsv::readLine(file_, buf, sizeof(buf));
    if (r == TrajCsv::RD_IO_ERROR) return NX_IO;
    if (r == TrajCsv::RD_EOF) return NX_CORRUPT;          // footer is mandatory
    if (r == TrajCsv::RD_TOO_LONG) return NX_CORRUPT;
    line_++;
    switch (TrajCsv::parseLine(buf, s, info)) {
      case TrajCsv::LT_SAMPLE: return NX_SAMPLE;
      case TrajCsv::LT_FOOTER: return NX_END;
      case TrajCsv::LT_HEADER:
      case TrajCsv::LT_COLUMNS:
      case TrajCsv::LT_COMMENT:
      case TrajCsv::LT_EMPTY:  continue;
      default: return NX_CORRUPT;
    }
  }
}
