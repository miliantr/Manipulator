#include "SDManager.h"
#include "Config.h"
#include "TrajectoryCsv.h"
#include <string.h>

static const char LAST_FILE[] = "LAST.TXT";

bool SDManager::begin() {
  // SS (D53) is also the card's CS, so it is an output: SPI stays in master mode.
  pinMode(PIN_SD_CS, OUTPUT);
  digitalWrite(PIN_SD_CS, HIGH);
  ready_ = SD.begin(SD_SPI_CLOCK_HZ, PIN_SD_CS); // bounded by the SD library's init timeout
  last_[0] = 0;
  return ready_;
}

bool SDManager::reinit() {
  SD.end();
  return begin();
}

void SDManager::makeName(uint16_t index, char* out) {
  snprintf(out, 13, "TRAJ%03u.CSV", index);
}

bool SDManager::isTrajectoryName(const char* name, uint16_t* index) {
  if (strlen(name) != 11) return false;
  if (strncmp(name, "TRAJ", 4) != 0 || strcmp(name + 7, ".CSV") != 0) return false;
  uint16_t v = 0;
  for (uint8_t i = 4; i < 7; ++i) {
    if (name[i] < '0' || name[i] > '9') return false;
    v = v * 10 + (name[i] - '0');
  }
  if (v == 0) return false;
  if (index) *index = v;
  return true;
}

bool SDManager::checkFooter(const char* name, uint32_t* samples) {
  if (!ready_) return false;
  File f = SD.open(name, FILE_READ);
  if (!f) return false;
  const uint32_t size = f.size();
  if (size < 10) { f.close(); return false; }
  const uint32_t start = size > 64 ? size - 64 : 0;
  char buf[65];
  int n = -1;
  if (f.seek(start)) n = f.read(buf, (uint16_t)(size - start));
  f.close();
  if (n <= 0) return false;
  buf[n] = 0;

  // Footer must be the last line of the file.
  char* last = nullptr;
  for (char* s = strstr(buf, "#END,"); s; s = strstr(s + 5, "#END,")) last = s;
  if (!last) return false;
  char* nl = strchr(last, '\n');
  if (!nl) return false;
  for (char* r = nl + 1; *r; ++r) if (*r != '\r' && *r != '\n' && *r != ' ') return false;
  *nl = 0;
  if (nl > last && *(nl - 1) == '\r') *(nl - 1) = 0;

  TrajSample dummy;
  TrajCsv::LineInfo info;
  if (TrajCsv::parseLine(last, dummy, info) != TrajCsv::LT_FOOTER) return false;
  if (samples) *samples = info.footerSamples;
  return true;
}

bool SDManager::readLastFile(char* out, uint8_t size) {
  out[0] = 0;
  File f = SD.open(LAST_FILE, FILE_READ);
  if (!f) return false;
  const TrajCsv::ReadResult r = TrajCsv::readLine(f, out, size);
  f.close();
  if (r != TrajCsv::RD_OK) return false;
  // trim trailing blanks
  uint8_t n = strlen(out);
  while (n > 0 && (out[n - 1] == ' ' || out[n - 1] == '\t')) out[--n] = 0;
  return n > 0;
}

bool SDManager::setLast(const char* name) {
  if (!ready_) return false;
  // The SD library has no rename(), and FILE_WRITE appends, so: remove, write, verify.
  if (SD.exists(LAST_FILE) && !SD.remove(LAST_FILE)) return false;
  File f = SD.open(LAST_FILE, FILE_WRITE);
  if (!f) return false;
  size_t w = f.print(name);
  w += f.print('\n');
  f.flush();
  const bool ok = (w == strlen(name) + 1) && !f.getWriteError();
  f.close();
  if (!ok) return false;
  char check[16];
  if (!readLastFile(check, sizeof(check)) || strcmp(check, name) != 0) return false;
  strncpy(last_, name, sizeof(last_) - 1);
  last_[sizeof(last_) - 1] = 0;
  return true;
}

bool SDManager::loadLast() {
  last_[0] = 0;
  if (!ready_) return false;
  char name[16];
  if (readLastFile(name, sizeof(name)) && isTrajectoryName(name, nullptr) && SD.exists(name) &&
      checkFooter(name, nullptr)) {
    strncpy(last_, name, sizeof(last_) - 1);
    last_[sizeof(last_) - 1] = 0;
    return true;
  }
  if (name[0]) {
    Serial.print(F("SD: LAST.TXT points to missing/incomplete file '"));
    Serial.print(name);
    Serial.println(F("'"));
  }
  return recoverLast();
}

// Newest (highest-numbered) file with a valid footer. Only used when LAST.TXT
// is missing or invalid (e.g. power lost between remove and rewrite).
bool SDManager::recoverLast() {
  char name[13];
  for (uint16_t i = 999; i >= 1; --i) {
    makeName(i, name);
    if (!SD.exists(name)) continue;
    if (!checkFooter(name, nullptr)) continue;
    Serial.print(F("SD: recovered last valid trajectory: /"));
    Serial.println(name);
    if (!setLast(name)) {
      strncpy(last_, name, sizeof(last_) - 1);
      last_[sizeof(last_) - 1] = 0;
    }
    return true;
  }
  return false;
}

bool SDManager::nextFreeName(char* out) {
  if (!ready_) return false;
  uint16_t start = 1;
  uint16_t idx;
  if (hasLast() && isTrajectoryName(last_, &idx)) start = idx + 1;
  for (uint16_t k = 0; k < 999; ++k) {
    const uint16_t i = (uint16_t)(((start - 1 + k) % 999) + 1);
    makeName(i, out);
    if (!SD.exists(out)) return true;
  }
  return false;
}

void SDManager::list(Print& out) {
  if (!ready_) { out.println(F("SD not available.")); return; }
  File root = SD.open("/");
  if (!root) { out.println(F("SD: cannot open root directory.")); return; }
  uint16_t count = 0;
  for (;;) {
    File e = root.openNextFile();
    if (!e) break;
    if (!e.isDirectory()) {
      out.print(F("  /")); out.print(e.name());
      out.print(F("  ")); out.print((unsigned long)e.size()); out.println(F(" B"));
      count++;
    }
    e.close();
  }
  root.close();
  out.print(count); out.println(F(" file(s)."));
}
