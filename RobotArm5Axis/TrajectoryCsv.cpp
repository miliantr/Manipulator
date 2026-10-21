#include "TrajectoryCsv.h"
#include <stdlib.h>
#include <string.h>

namespace TrajCsv {

ReadResult readLine(File& f, char* buf, uint8_t size) {
  uint8_t n = 0;
  bool any = false;
  for (;;) {
    const int c = f.read();
    if (c < 0) {
      if (f.position() < f.size()) { buf[n] = 0; return RD_IO_ERROR; }
      buf[n] = 0;
      return any ? RD_OK : RD_EOF;
    }
    any = true;
    if (c == '\n') break;
    if (c == '\r') continue;
    if (n >= size - 1) { buf[n] = 0; return RD_TOO_LONG; } // stop immediately: malformed anyway
    buf[n++] = (char)c;
  }
  buf[n] = 0;
  return RD_OK;
}

static bool parseU32(const char*& p, uint32_t& out) {
  if (*p < '0' || *p > '9') return false;
  char* end;
  const unsigned long v = strtoul(p, &end, 10);
  if (end == p) return false;
  out = v;
  p = end;
  return true;
}

static bool parseF(const char*& p, float& out) {
  if (!((*p >= '0' && *p <= '9') || *p == '-' || *p == '+' || *p == '.')) return false;
  char* end;
  const double v = strtod(p, &end);
  if (end == p || isnan(v) || isinf(v)) return false;
  out = (float)v;
  p = end;
  return true;
}

static bool comma(const char*& p) {
  if (*p != ',') return false;
  ++p;
  return true;
}

static bool atEnd(const char* p) {
  while (*p == ' ' || *p == '\t') ++p;
  return *p == 0;
}

LineType parseLine(const char* line, TrajSample& s, LineInfo& info) {
  const char* p = line;
  while (*p == ' ' || *p == '\t') ++p;
  if (*p == 0) return LT_EMPTY;

  if (strncmp(p, "#ROBOT5,", 8) == 0) {
    p += 8;
    if (!parseU32(p, info.headerVersion) || !comma(p) || !parseU32(p, info.headerPeriod) || !atEnd(p))
      return LT_MALFORMED;
    return LT_HEADER;
  }
  if (strncmp(p, "#END,", 5) == 0) {
    p += 5;
    if (!parseU32(p, info.footerSamples) || !comma(p) || !parseU32(p, info.footerDuration) || !atEnd(p))
      return LT_MALFORMED;
    return LT_FOOTER;
  }
  if (*p == '#') return LT_COMMENT;
  if (strncmp(p, "t_ms,", 5) == 0) return LT_COLUMNS;

  TrajSample tmp;
  if (!parseU32(p, tmp.t)) return LT_MALFORMED;
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) {
    if (!comma(p) || !parseF(p, tmp.q[j])) return LT_MALFORMED;
    if (fabs(tmp.q[j]) > TRAJ_ABS_ANGLE_MAX) return LT_MALFORMED;
  }
  if (!atEnd(p)) return LT_MALFORMED;
  s = tmp;
  return LT_SAMPLE;
}

static bool append(char* buf, uint8_t size, uint8_t& n, const char* src) {
  while (*src) {
    if (n + 1 >= size) return false;
    buf[n++] = *src++;
  }
  buf[n] = 0;
  return true;
}

uint8_t formatSample(char* buf, uint8_t size, const TrajSample& s) {
  char num[16];
  uint8_t n = 0;
  buf[0] = 0;
  ultoa(s.t, num, 10);
  if (!append(buf, size, n, num)) return 0;
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) {
    float v = s.q[j];
    if (v > TRAJ_ABS_ANGLE_MAX) v = TRAJ_ABS_ANGLE_MAX;
    if (v < -TRAJ_ABS_ANGLE_MAX) v = -TRAJ_ABS_ANGLE_MAX;
    dtostrf(v, 1, 2, num);
    if (!append(buf, size, n, ",") || !append(buf, size, n, num)) return 0;
  }
  if (!append(buf, size, n, "\n")) return 0;
  return n;
}

} // namespace TrajCsv
