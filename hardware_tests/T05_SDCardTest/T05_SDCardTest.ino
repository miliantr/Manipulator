// =============================================================================
// T05_SDCardTest - microSD on hardware SPI (CS=D53, MOSI=D51, MISO=D50, SCK=D52).
//
//  i  card info       : card type, FAT type, capacity (low-level Sd2Card/SdVolume)
//  w  write/verify    : writes 1000 CSV lines, reads them back, compares
//  b  logging bench   : emulates teaching: 50 Hz trajectory lines for 10 s with
//                       1 s flushes, reports max write latency and overruns
//  l  list            : root directory with sizes (shows TRAJnnn.CSV / LAST.TXT)
//  p  low-level probe: sends CMD0 by hand, shows the raw MISO bytes
//  k  SPI loopback: remove the module's MOSI/MISO wires, jumper D51->D50
//  a  run i + w + b
//  h  help
// Only its own file SDTEST.CSV is created and deleted; robot files are untouched.
//
// Serial Monitor: 115200 baud, line ending "Newline".
// =============================================================================
#include <SPI.h>
#include <SD.h>

const uint8_t PIN_SD_CS = 53;
const uint8_t PIN_ENABLE = 7;     // TB6600 ENA+
const char* TEST_FILE = "SDTEST.CSV";

Sd2Card card;
SdVolume volume;
bool sdReady = false;
// SPI clock for file operations (the card is always initialised at 250 kHz).
// The robot firmware uses 1 MHz. Cycle with "c" to find what your wiring handles.
const uint32_t CLOCKS[5] = {4000000UL, 2000000UL, 1000000UL, 500000UL, 250000UL};
uint8_t clockIdx = 2;

bool mountSD() {
  SD.end();
  sdReady = SD.begin(CLOCKS[clockIdx], PIN_SD_CS);
  if (!sdReady) {
    Serial.print(F("SD.begin FAILED at ")); Serial.print(CLOCKS[clockIdx] / 1000);
    Serial.println(F(" kHz: no card / not FAT16-FAT32 / wiring."));
  }
  return sdReady;
}

// Meaning of Sd2Card::errorCode() for the initialisation phase.
void explainError(uint8_t code, uint8_t data) {
  Serial.print(F("error 0x")); Serial.print(code, HEX);
  Serial.print(F(" (last card response 0x")); Serial.print(data, HEX); Serial.println(F(")"));
  switch (code) {
    case 0x01: Serial.println(F("  = no answer to CMD0 (reset): the card is not talking at all ->"));
               Serial.println(F("    wiring / module power / CS / card not inserted. See the probe below.")); break;
    case 0x02: Serial.println(F("  = CMD8 answer corrupted: noisy lines or a very old card.")); break;
    case 0x06: Serial.println(F("  = CMD58 (read OCR) failed: signal quality.")); break;
    case 0x08: Serial.println(F("  = ACMD41 timeout: the card answers but never finishes power-up ->"));
               Serial.println(F("    module supply too weak / wrong voltage, or a faulty card. Try another card.")); break;
    default:   Serial.println(F("  = data/timing error after init: signal quality (long wires) or a bad card.")); break;
  }
}

void printChecklist() {
  Serial.println(F("\nCHECKLIST:"));
  Serial.println(F(" 1. On the MEGA the SPI pins are D50 MISO, D51 MOSI, D52 SCK, D53 CS."));
  Serial.println(F("    NOT D11/D12/D13 like on the Uno (in this robot D10/D11 are servos 1/2!)."));
  Serial.println(F("    The 6-pin ICSP header next to the ATmega2560 carries the same SPI signals."));
  Serial.println(F(" 2. Module power: module with regulator + level shifter -> VCC to 5V."));
  Serial.println(F("    A bare 3.3V module must not get 5V signals (needs a level shifter)."));
  Serial.println(F(" 3. GND of the module connected to Mega GND."));
  Serial.println(F(" 4. Card pushed in until it clicks; microSD/SDHC <= 32 GB, FAT32. Try a second card."));
  Serial.println(F(" 5. Wires short (< 15-20 cm), no loose breadboard contacts."));
  Serial.println(F(" 6. 'k' = loopback test of the Mega SPI pins (see help)."));
}

// Sends CMD0 by hand at 250 kHz and shows what comes back on MISO.
void rawProbe() {
  Serial.println(F("\n--- low-level probe: CMD0 (card reset) at 250 kHz ---"));
  SD.end();
  pinMode(PIN_SD_CS, OUTPUT);
  digitalWrite(PIN_SD_CS, HIGH);
  SPI.begin();
  bool got01 = false, all00 = true, allFF = true;
  for (uint8_t attempt = 1; attempt <= 3 && !got01; ++attempt) {
    SPI.beginTransaction(SPISettings(250000, MSBFIRST, SPI_MODE0));
    digitalWrite(PIN_SD_CS, HIGH);
    for (uint8_t i = 0; i < 10; ++i) SPI.transfer(0xFF);     // >= 74 clocks: enter SPI mode
    digitalWrite(PIN_SD_CS, LOW);
    const uint8_t cmd0[6] = {0x40, 0x00, 0x00, 0x00, 0x00, 0x95};
    for (uint8_t i = 0; i < 6; ++i) SPI.transfer(cmd0[i]);
    Serial.print(F("attempt ")); Serial.print(attempt); Serial.print(F(": MISO bytes"));
    for (uint8_t i = 0; i < 10; ++i) {
      const uint8_t r = SPI.transfer(0xFF);
      Serial.print(' ');
      if (r < 0x10) Serial.print('0');
      Serial.print(r, HEX);
      if (r == 0x01) got01 = true;
      if (r != 0x00) all00 = false;
      if (r != 0xFF) allFF = false;
    }
    Serial.println();
    digitalWrite(PIN_SD_CS, HIGH);
    SPI.transfer(0xFF);
    SPI.endTransaction();
    delay(20);
  }
  if (got01) {
    Serial.println(F("RESULT: the card answers CMD0 with 0x01 -> MOSI, MISO, SCK and CS are wired correctly."));
    Serial.println(F("        Remaining causes: module power during init, card type/format, flaky contact."));
  } else if (allFF) {
    Serial.println(F("RESULT: MISO stays HIGH (0xFF) - the card never answers."));
    Serial.println(F("        Card not inserted / module not powered / CS, SCK or MOSI on the wrong pin,"));
    Serial.println(F("        or MISO not connected to D50."));
  } else if (all00) {
    Serial.println(F("RESULT: MISO stuck LOW (0x00) - MISO shorted to GND, on the wrong pin,"));
    Serial.println(F("        or the module's level shifter is not powered."));
  } else {
    Serial.println(F("RESULT: random bytes - noise, or MOSI and MISO swapped."));
  }
}

// Jumper D51 (MOSI) -> D50 (MISO) with the module's MOSI/MISO wires removed.
void loopbackTest() {
  Serial.println(F("\n--- SPI loopback (module MISO/MOSI disconnected, jumper D51 -> D50) ---"));
  SD.end();
  SPI.begin();
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  const uint8_t pattern[5] = {0x00, 0xFF, 0x55, 0xAA, 0x3C};
  uint8_t ok = 0;
  for (uint8_t i = 0; i < 5; ++i) {
    const uint8_t r = SPI.transfer(pattern[i]);
    Serial.print(F("  sent 0x")); Serial.print(pattern[i], HEX); Serial.print(F(" got 0x")); Serial.println(r, HEX);
    if (r == pattern[i]) ok++;
  }
  SPI.endTransaction();
  if (ok == 5) Serial.println(F("LOOPBACK PASS: the Mega's SPI pins D51/D50/D52 work -> the fault is on the module/card side."));
  else Serial.println(F("LOOPBACK FAIL: jumper not between D51 and D50, or those pins are damaged."));
  Serial.println(F("Reconnect the module before the next test."));
}

void cardInfo() {
  Serial.println(F("\n--- card info ---"));
  SD.end();
  if (!card.init(SPI_HALF_SPEED, PIN_SD_CS)) {
    Serial.print(F("card.init FAILED (4 MHz): "));
    explainError(card.errorCode(), card.errorData());
    Serial.println(F("Retrying at 2 MHz ..."));
    if (!card.init(SPI_QUARTER_SPEED, PIN_SD_CS)) {
      Serial.print(F("card.init FAILED (2 MHz): "));
      explainError(card.errorCode(), card.errorData());
      rawProbe();
      printChecklist();
      sdReady = false;
      return;
    }
    Serial.println(F("Works at 2 MHz only -> signal quality problem: shorten the SPI wires,"));
    Serial.println(F("common GND, avoid breadboard contacts. File tests use the clock set with 'c'."));
  }
  Serial.print(F("Card type: "));
  switch (card.type()) {
    case SD_CARD_TYPE_SD1:  Serial.println(F("SD1")); break;
    case SD_CARD_TYPE_SD2:  Serial.println(F("SD2")); break;
    case SD_CARD_TYPE_SDHC: Serial.println(F("SDHC/SDXC")); break;
    default:                Serial.println(F("unknown")); break;
  }
  if (!volume.init(card)) {
    Serial.println(F("No FAT16/FAT32 partition. Format the card as FAT32 (<= 32 GB)."));
    sdReady = false;
    return;
  }
  Serial.print(F("File system: FAT")); Serial.println(volume.fatType());
  const uint32_t sizeMB = (uint32_t)((uint64_t)volume.blocksPerCluster() * volume.clusterCount() / 2048);
  Serial.print(F("Volume size: ")); Serial.print(sizeMB); Serial.println(F(" MB"));
  Serial.print(F("Cluster size: ")); Serial.print(volume.blocksPerCluster() * 512UL); Serial.println(F(" bytes"));
  mountSD();
  if (sdReady) Serial.println(F("Mounted OK."));
}

void writeVerify() {
  Serial.print(F("\n--- write / read-back verify (1000 lines) at "));
  Serial.print(CLOCKS[clockIdx] / 1000); Serial.println(F(" kHz ---"));
  if (!mountSD()) return;
  SD.remove(TEST_FILE);
  File f = SD.open(TEST_FILE, FILE_WRITE);
  if (!f) { Serial.println(F("Cannot create file (write-protected or full?)")); return; }
  char buf[64];
  uint32_t maxUs = 0, bytes = 0;
  const uint32_t t0 = millis();
  bool writeOk = true;
  for (uint16_t i = 0; i < 1000; ++i) {
    const int n = snprintf(buf, sizeof(buf), "%u,%u.25,%u.50,%u.75,-%u.10,%u.90\n", i * 20, i % 300, i % 250, i % 200, i % 90, i % 180);
    const uint32_t s = micros();
    if (f.write((const uint8_t*)buf, n) != (size_t)n) { writeOk = false; break; }
    maxUs = max(maxUs, micros() - s);
    bytes += n;
  }
  f.close();
  const uint32_t ms = millis() - t0;
  if (!writeOk) { Serial.println(F("WRITE FAILED (card full / removed?)")); return; }
  Serial.print(F("Wrote ")); Serial.print(bytes); Serial.print(F(" B in ")); Serial.print(ms);
  Serial.print(F(" ms (")); Serial.print(ms ? bytes / ms : 0); Serial.print(F(" kB/s), max single write "));
  Serial.print(maxUs); Serial.println(F(" us"));

  f = SD.open(TEST_FILE, FILE_READ);
  if (!f) { Serial.println(F("Cannot reopen file")); return; }
  uint16_t lineNo = 0, errors = 0;
  uint8_t pos = 0;
  char got[64];
  while (f.available()) {
    const int c = f.read();
    if (c < 0) { errors++; break; }
    if (c != '\n') { if (pos < sizeof(got) - 1) got[pos++] = (char)c; continue; }
    got[pos] = 0; pos = 0;
    const uint16_t i = lineNo++;
    snprintf(buf, sizeof(buf), "%u,%u.25,%u.50,%u.75,-%u.10,%u.90", i * 20, i % 300, i % 250, i % 200, i % 90, i % 180);
    if (strcmp(buf, got) != 0) errors++;
  }
  f.close();
  SD.remove(TEST_FILE);
  Serial.print(F("Read back ")); Serial.print(lineNo); Serial.print(F(" lines, mismatches: ")); Serial.println(errors);
  Serial.println((lineNo == 1000 && errors == 0) ? F("RESULT: PASS") : F("RESULT: FAIL"));
}

void loggingBench() {
  Serial.print(F("\n--- teaching emulation: 50 Hz for 10 s, flush every 1 s, at "));
  Serial.print(CLOCKS[clockIdx] / 1000); Serial.println(F(" kHz ---"));
  if (!mountSD()) return;
  SD.remove(TEST_FILE);
  File f = SD.open(TEST_FILE, FILE_WRITE);
  if (!f) { Serial.println(F("Cannot create file")); return; }
  char buf[64];
  uint32_t next = millis(), start = next, lastFlush = next, maxUs = 0, sumUs = 0;
  uint16_t samples = 0, overruns = 0, slow = 0;
  while (samples < 500) {
    if ((int32_t)(millis() - next) < 0) continue;
    if (millis() - next >= 20) overruns++;
    next += 20;
    const int n = snprintf(buf, sizeof(buf), "%lu,135.21,140.02,128.77,150.33,-12.40\n", (unsigned long)(millis() - start));
    const uint32_t s = micros();
    if (f.write((const uint8_t*)buf, n) != (size_t)n) { Serial.println(F("WRITE FAILED")); f.close(); return; }
    if (millis() - lastFlush >= 1000) { f.flush(); lastFlush = millis(); }
    const uint32_t d = micros() - s;
    maxUs = max(maxUs, d); sumUs += d;
    if (d > 20000) slow++;
    samples++;
  }
  f.close();
  SD.remove(TEST_FILE);
  Serial.print(F("Samples ")); Serial.print(samples);
  Serial.print(F(", mean write ")); Serial.print(sumUs / samples);
  Serial.print(F(" us, worst ")); Serial.print(maxUs);
  Serial.print(F(" us, writes > 20 ms: ")); Serial.print(slow);
  Serial.print(F(", missed sample slots: ")); Serial.println(overruns);
  if (maxUs < 20000) Serial.println(F("RESULT: excellent - no stall longer than one sample period."));
  else if (maxUs < 100000) Serial.println(F("RESULT: OK - occasional stalls (normal for SD); robot records true timestamps."));
  else Serial.println(F("RESULT: slow card - stalls > 100 ms. Use a better / freshly formatted card."));
}

void listFiles() {
  Serial.println(F("\n--- root directory ---"));
  if (!mountSD()) return;
  File root = SD.open("/");
  uint16_t n = 0;
  while (true) {
    File e = root.openNextFile();
    if (!e) break;
    Serial.print(F("  /")); Serial.print(e.name());
    if (e.isDirectory()) Serial.println(F("/"));
    else { Serial.print(F("  ")); Serial.print((unsigned long)e.size()); Serial.println(F(" B")); }
    e.close();
    n++;
  }
  root.close();
  Serial.print(n); Serial.println(F(" entries."));
  if (SD.exists("LAST.TXT")) {
    File f = SD.open("LAST.TXT");
    Serial.print(F("LAST.TXT -> "));
    while (f.available()) Serial.write(f.read());
    f.close();
  }
}

void printHelp() {
  Serial.println(F("\n=== T05 SD CARD TEST ==="));
  Serial.println(F("i card info | w write/verify | b logging benchmark | l list files | a all | h help"));
  Serial.println(F("p low-level CMD0 probe | k SPI loopback (module MOSI/MISO off, jumper D51->D50)"));
  Serial.println(F("c change SPI clock for file tests: 4000 > 2000 > 1000 > 500 > 250 kHz (robot uses 1000)"));
  Serial.print(F("current clock: ")); Serial.print(CLOCKS[clockIdx] / 1000); Serial.println(F(" kHz"));
}

void setup() {
  pinMode(PIN_ENABLE, OUTPUT); digitalWrite(PIN_ENABLE, HIGH);   // stepper off
  pinMode(PIN_SD_CS, OUTPUT);  digitalWrite(PIN_SD_CS, HIGH);    // SS must be output
  Serial.begin(115200);
  printHelp();
  cardInfo();
}

void loop() {
  if (!Serial.available()) return;
  const char c = Serial.read();
  switch (c) {
    case 'i': cardInfo(); break;
    case 'w': writeVerify(); break;
    case 'b': loggingBench(); break;
    case 'l': listFiles(); break;
    case 'a': cardInfo(); writeVerify(); loggingBench(); break;
    case 'p': rawProbe(); printChecklist(); break;
    case 'k': loopbackTest(); break;
    case 'h': printHelp(); break;
    case 'c':
      clockIdx = (clockIdx + 1) % 5;
      Serial.print(F("SPI clock for file tests: ")); Serial.print(CLOCKS[clockIdx] / 1000); Serial.println(F(" kHz"));
      break;
    default: break;
  }
}
