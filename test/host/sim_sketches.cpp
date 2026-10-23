// Host simulation of the hardware test sketches (hardware_tests/).
// Each sketch .ino is compiled unchanged together with this file, built with
// -DSKETCH_T0n, and driven through Serial / keypad / plant events.
#include "Arduino.h"
#include "Servo.h"
#include "SD.h"
#include "EEPROM.h"
#include "Keypad.h"
#include "sim_plant.h"
#include "SPI.h"

void setup();
void loop();

extern std::vector<std::pair<uint64_t, std::string>> g_serialLines;
extern bool g_echo;
extern volatile uint8_t g_portB;

static int g_pass = 0, g_fail = 0;
#define CHECK(cond, ...)                                             \
  do {                                                               \
    char _m[256];                                                    \
    snprintf(_m, sizeof(_m), __VA_ARGS__);                           \
    if (cond) { g_pass++; printf("  PASS  %s\n", _m); }              \
    else { g_fail++; printf("  FAIL  %s\n", _m); }                   \
  } while (0)

static void runLoop(double ms) {
  const uint64_t end = g_simUs + (uint64_t)(ms * 1000);
  while (g_simUs < end) { sim_consume(10); loop(); }
}
static void send(const std::string& s, double thenMs = 60) {
  for (char c : s) Serial.in.push_back(c);
  Serial.in.push_back('\n');
  runLoop(thenMs);
}
static size_t mark() { return g_serialLines.size(); }
static const std::string* findLine(const char* s, size_t from = 0) {
  for (size_t i = from; i < g_serialLines.size(); ++i)
    if (g_serialLines[i].second.find(s) != std::string::npos) return &g_serialLines[i].second;
  return nullptr;
}
static const std::string* lastLine(const char* s, size_t from = 0) {
  for (size_t i = g_serialLines.size(); i-- > from;)
    if (g_serialLines[i].second.find(s) != std::string::npos) return &g_serialLines[i].second;
  return nullptr;
}
static int countLines(const char* s, size_t from = 0) {
  int n = 0;
  for (size_t i = from; i < g_serialLines.size(); ++i)
    if (g_serialLines[i].second.find(s) != std::string::npos) n++;
  return n;
}
static uint64_t lineTime(const char* s, size_t from) {
  for (size_t i = from; i < g_serialLines.size(); ++i)
    if (g_serialLines[i].second.find(s) != std::string::npos) return g_serialLines[i].first;
  return 0;
}
static bool runUntil(const char* s, size_t from, double timeoutMs) {
  const uint64_t end = g_simUs + (uint64_t)(timeoutMs * 1000);
  while (g_simUs < end && !findLine(s, from)) { sim_consume(10); loop(); }
  return findLine(s, from) != nullptr;
}
static void show(const std::string* l) { if (l) printf("      | %s\n", l->c_str()); }
static bool servoAttached(int pin) { return g_servoAttached[pin]; }
static bool driverEnabled() { return (g_portB & 0x40) == 0; }

// =============================================================================
#if defined(SKETCH_T01)
static const char* NAME = "T01_SystemCheck";
static void scenario() {
  printf("[a] healthy system, key pressed during the keypad window\n");
  sim_at(g_simUs + 3000000, [] { g_keyDown = '5'; });
  sim_at(g_simUs + 3200000, [] { g_keyDown = 0; });
  size_t m = mark();
  setup();
  show(lastLine("PASS ", m));
  CHECK(findLine("PASS 10   WARN 1   FAIL 0", m), "10 PASS, 1 WARN (no calibration yet), 0 FAIL");
  CHECK(findLine("got key '5'", m), "keypad key detected");
  CHECK(!driverEnabled() && !servoAttached(6), "outputs safe (TB6600 disabled, no servo pulses)");

  printf("[b] faults: POT2 wiper open, no magnet, no SD card, no key\n");
  sp[1].potOpen = true; bp.magnet = false; g_fs.present = false;
  m = mark();
  send("r");
  show(lastLine("PASS ", m));
  CHECK(findLine("[FAIL] pot value - at supply rail", m), "open pot wiper reported");
  CHECK(findLine("[FAIL] magnet - not detected", m), "missing magnet reported");
  CHECK(findLine("[FAIL] SD init", m), "missing SD card reported");
  CHECK(findLine("[WARN] keypad", m), "no key -> WARN");
  CHECK(findLine("FAIL 3", m), "3 failures counted");
  sp[1].potOpen = false; bp.magnet = true; g_fs.present = true;

  printf("[c] AS5600 not connected\n");
  bp.present = false;
  m = mark();
  send("r");
  CHECK(findLine("[FAIL] AS5600 at 0x36 - no answer", m), "missing AS5600 reported");
  bp.present = true;

  printf("[d] POT3 floating, POT1 near its track end, POT4 (end-at-rail pot) at 1023\n");
  sp[2].potFloat = true;
  const double t1 = sp[0].theta, t4 = sp[3].theta, r4 = sp[3].r0;
  sp[0].theta = 293;        // raw ~998
  sp[3].r0 = 1050; sp[3].theta = 5;   // raw 1023
  m = mark();
  send("r");
  CHECK(findLine("[FAIL] pot input - FLOATING", m), "floating wiper -> FAIL (not just WARN)");
  CHECK(findLine("[WARN] pot value - near the end of the pot track", m), "POT1 near its end -> WARN");
  CHECK(findLine("[WARN] pot value - at 0/1023 = end of this pot's track", m) && !findLine("[FAIL] pot value", m),
        "POT4 at 1023 -> WARN 'expected', not FAIL");
  sp[2].potFloat = false;
  sp[0].theta = t1; sp[3].theta = t4; sp[3].r0 = r4;
}

// =============================================================================
#elif defined(SKETCH_T02)
static const char* NAME = "T02_PotTest";
static void scenario() {
  setup();
  runLoop(1000);
  const std::string* l = lastLine("POT1 raw");
  show(l);
  int raw = -1, mn, mx, span;
  if (l) sscanf(l->c_str(), "POT1 raw %d | min %d max %d span %d", &raw, &mn, &mx, &span);
  CHECK(abs(raw - 492) <= 2, "POT1 raw %d (plant 492)", raw);
  CHECK(findLine("| OK"), "status OK at rest");

  printf("[b] sweep joint 1 by hand 30 -> 240 deg\n");
  send("r");
  sp[0].theta = 30; runLoop(700);
  for (double a = 30; a <= 240; a += 1) { sp[0].theta = a; runLoop(10); }
  runLoop(700);
  l = lastLine("POT1 raw");
  show(l);
  if (l) sscanf(l->c_str(), "POT1 raw %d | min %d max %d span %d", &raw, &mn, &mx, &span);
  CHECK(abs(mn - 156) <= 2 && abs(mx - 828) <= 2 && abs(span - 672) <= 4, "min %d (156) max %d (828) span %d", mn, mx, span);

  printf("[c] faults\n");
  sp[2].potOpen = true; runLoop(700);
  show(lastLine("POT3 raw"));
  CHECK(lastLine("POT3 raw") && lastLine("POT3 raw")->find("RAIL") != std::string::npos, "open wiper -> RAIL");
  sp[2].potOpen = false;
  sp[2].potFloat = true; runLoop(700);
  show(lastLine("POT3 raw"));
  CHECK(lastLine("POT3 raw")->find("FLOAT") != std::string::npos, "floating wiper -> FLOAT");
  sp[2].potFloat = false;
  const double t1 = sp[0].theta, t4 = sp[3].theta, r4 = sp[3].r0;
  sp[0].theta = 293;                   // POT1 raw ~998
  sp[3].r0 = 1050; sp[3].theta = 5;    // POT4 raw 1023
  runLoop(700);
  show(lastLine("POT1 raw"));
  show(lastLine("POT4 raw"));
  CHECK(lastLine("POT1 raw")->find("EDGE") != std::string::npos, "POT1 near its track end -> EDGE");
  CHECK(lastLine("POT4 raw")->find("END") != std::string::npos, "POT4 (end-at-rail pot) at 1023 -> END, not RAIL");
  sp[0].theta = t1; sp[3].theta = t4; sp[3].r0 = r4;

  printf("[d] plotter stream\n");
  size_t m = mark();
  send("1", 500);
  const int n = countLines("raw:", m);
  CHECK(n >= 20 && n <= 30, "focus 1: %d lines in 0.5 s (~50 Hz)", n);
  send("0");
}

// =============================================================================
#elif defined(SKETCH_T03)
static const char* NAME = "T03_AS5600Test";
static void scenario() {
  size_t m = mark();
  setup();
  CHECK(findLine("device at 0x36  <- AS5600", m), "I2C scan finds the AS5600");
  runLoop(300);
  send("z");
  runLoop(300);
  printf("[b] turn the base by hand 0 -> +400 deg (crosses the 4095/0 wrap)\n");
  for (double a = 0; a <= 400; a += 1) { bp.theta = a; runLoop(10); }
  runLoop(600);
  const std::string* l = lastLine("unwrapped");
  show(l);
  float un = 0;
  if (l) { const size_t p = l->find("unwrapped "); sscanf(l->c_str() + p, "unwrapped %f", &un); }
  CHECK(fabs(fabs(un) - 400) < 1.0, "unwrapped angle %.2f (|400|, sign follows magnet orientation)", un);
  CHECK(l && l->find("MD=1 ML=0 MH=0") != std::string::npos, "magnet status OK");

  printf("[c] faults\n");
  bp.magnet = false; runLoop(600);
  CHECK(lastLine("MD=0"), "magnet removed -> MD=0");
  bp.magnet = true;
  bp.present = false;
  m = mark();
  runLoop(600);
  CHECK(findLine("READ ERROR", m), "bus lost -> READ ERROR");
  bp.present = true;
  m = mark();
  send("f", 300);
  CHECK(countLines("angle:", m) >= 10, "fast stream for plotter");
}

// =============================================================================
#elif defined(SKETCH_T04)
static const char* NAME = "T04_KeypadTest";
static void scenario() {
  setup();
  const char* all = "123A456B789C*0#D";
  size_t m = mark();
  for (const char* k = all; *k; ++k) { g_keyDown = *k; runLoop(120); g_keyDown = 0; runLoop(120); }
  CHECK(findLine("*** ALL 16 KEYS OK ***", m), "all 16 keys ticked off");
  CHECK(countLines("PRESSED", m) == 16 && countLines("RELEASED", m) == 16, "16 PRESSED + 16 RELEASED events");
  CHECK(findLine("Key 'B'  R2 C4", m), "row/column reported correctly ('B' = R2 C4)");
  CHECK(findLine("Key '#'  R4 C3  PRESSED   robot function: STOP", m), "robot function shown for '#'");
  m = mark();
  g_keyDown = '7'; runLoop(2000); g_keyDown = 0; runLoop(100);
  CHECK(findLine("HOLD", m) && findLine("row/column short", m), "long press -> HOLD + short-circuit hint");
  m = mark();
  send("r");
  g_keyDown = '1'; runLoop(120); g_keyDown = 0; runLoop(120);
  CHECK(findLine("progress 1/16", m), "checklist reset");
}

// =============================================================================
#elif defined(SKETCH_T05)
static const char* NAME = "T05_SDCardTest";
static void scenario() {
  size_t m = mark();
  setup();
  CHECK(findLine("Card type: SDHC/SDXC", m) && findLine("File system: FAT32", m) && findLine("Mounted OK.", m), "card info");
  show(findLine("Volume size", m));
  m = mark();
  send("w");
  show(findLine("Wrote", m));
  CHECK(findLine("Read back 1000 lines, mismatches: 0", m) && findLine("RESULT: PASS", m), "write / read-back verify PASS");
  CHECK(!g_fs.files.count("SDTEST.CSV"), "test file removed afterwards");
  CHECK(SD.lastClockHz == 1000000UL, "file tests default to the robot's 1 MHz");
  m = mark();
  send("c");
  send("w");
  CHECK(findLine("SPI clock for file tests: 500 kHz", m) && findLine("at 500 kHz", m) && findLine("RESULT: PASS", m) &&
        SD.lastClockHz == 500000UL, "'c' selects 500 kHz, write/verify runs at that clock");
  for (int i = 0; i < 4; ++i) send("c");   // 250 -> 4000 -> 2000 -> 1000 kHz
  CHECK(lastLine("SPI clock for file tests: 1000 kHz"), "clock cycles back to 1000 kHz");

  g_fs.files["LAST.TXT"] = "TRAJ003.CSV\n";
  g_fs.files["TRAJ003.CSV"] = std::string(1234, 'x');
  m = mark();
  send("b");
  show(findLine("Samples", m));
  show(findLine("RESULT", m));
  CHECK(findLine("Samples 500", m) && findLine("RESULT", m), "50 Hz logging benchmark completed");
  m = mark();
  send("l");
  CHECK(findLine("/TRAJ003.CSV  1234 B", m) && findLine("LAST.TXT -> TRAJ003.CSV", m), "listing shows robot files + LAST.TXT");
  CHECK(g_fs.files["TRAJ003.CSV"].size() == 1234, "robot files untouched");

  printf("[b] faults\n");
  g_fs.writeBudget = 5000;
  m = mark();
  send("w");
  CHECK(findLine("WRITE FAILED", m), "card full -> WRITE FAILED");
  g_fs.writeBudget = -1;
  g_fs.present = false;
  m = mark();
  send("i");
  CHECK(findLine("card.init FAILED", m) && findLine("no answer to CMD0", m), "no card -> card.init FAILED, CMD0 explained");
  CHECK(findLine("MISO stays HIGH", m) && findLine("NOT D11/D12/D13", m), "probe: MISO 0xFF diagnosis + Mega pin checklist");
  show(findLine("attempt 1: MISO bytes", m));

  printf("[c] card answers but init fails (weak supply)\n");
  g_fs.present = true;
  g_fs.initFails = true;
  m = mark();
  send("i");
  CHECK(findLine("ACMD41 timeout", m) && findLine("wired correctly", m), "ACMD41 + probe says wiring OK");
  show(findLine("attempt 1: MISO bytes", m));
  g_fs.initFails = false;

  printf("[d] SPI loopback\n");
  g_spiLoopback = true;
  m = mark();
  send("k");
  CHECK(findLine("LOOPBACK PASS", m), "jumper D51-D50 -> LOOPBACK PASS");
  g_spiLoopback = false;
  m = mark();
  send("k");
  CHECK(findLine("LOOPBACK FAIL", m), "no jumper -> LOOPBACK FAIL");
  m = mark();
  send("i");
  CHECK(findLine("Mounted OK.", m), "card works again");
}

// =============================================================================
#elif defined(SKETCH_T06)
static const char* NAME = "T06_EEPROMCheck";
static void scenario() {
  size_t m = mark();
  setup();
  CHECK(findLine("NO robot calibration stored", m), "blank EEPROM detected");
  const uint32_t magic = 0x35424F52UL;
  const uint16_t version = 2, size = 300, flags = 0x0103, period = 20;
  memcpy(EEPROM.mem + 0, &magic, 4);
  memcpy(EEPROM.mem + 4, &version, 2);
  memcpy(EEPROM.mem + 6, &size, 2);
  memcpy(EEPROM.mem + 8, &flags, 2);
  memcpy(EEPROM.mem + 10, &period, 2);
  m = mark();
  send("s");
  CHECK(findLine("magic OK, version 2", m) && findLine("flags 0x103", m), "record header decoded");
  CHECK(findLine("POT1 calibrated: yes", m) && findLine("POT3 calibrated: NO", m) && findLine("AS5600 zero: yes", m),
        "flags decoded per calibration step");
  CHECK(findLine("medium (key B): not set (SD card)", m) && findLine("EEPROM trajectory: none", m), "no medium/trajectory yet");
  EEPROM.mem[480] = 0xB5; EEPROM.mem[481] = 1; EEPROM.mem[482] = (uint8_t)~1;
  const uint32_t tm = 0x454A5254UL;
  const uint16_t tper = 50, tcnt = 201;
  memcpy(EEPROM.mem + 512, &tm, 4);
  memcpy(EEPROM.mem + 518, &tper, 2);
  memcpy(EEPROM.mem + 520, &tcnt, 2);
  m = mark();
  send("s");
  CHECK(findLine("medium (key B): Arduino EEPROM", m) && findLine("EEPROM trajectory: 201 samples @ 50 ms = 10.00 s", m),
        "medium and EEPROM trajectory shown");
  uint8_t before[4096];
  memcpy(before, EEPROM.mem, sizeof(before));
  EEPROM.mem[4090] = 0x3C;
  before[4090] = 0x3C;
  m = mark();
  send("t");
  CHECK(findLine("RESULT: PASS", m), "cell test PASS");
  CHECK(memcmp(before, EEPROM.mem, sizeof(before)) == 0, "EEPROM contents unchanged after the test");
  m = mark();
  send("d");
  CHECK(findLine("0000: 52 4F 42 35", m), "hex dump shows the magic");
}

// =============================================================================
#elif defined(SKETCH_T07)
static const char* NAME = "T07_ServoTest";
static void scenario() {
  setup();
  runLoop(300);
  send("s 1");
  send("p 1500", 20);
  CHECK(servoAttached(6) && g_servoPulse[6] == 1500, "servo 1 attached directly at 1500 us (preloaded)");
  runLoop(1500);
  show(lastLine("S1 RUN"));
  CHECK(lastLine("S1 RUN")->find("MOVING (pot increasing)") != std::string::npos, "1500 us moves servo 1 (true neutral 1472)");

  send("p 100", 20);
  CHECK(g_servoPulse[6] == 1575, "'p 100' = myservo.write(100) = 1575 us");
  send("x");
  printf("[b] scan the neutral band 1455..1490 us\n");
  int first = -1, last = -1;
  for (int p = 1455; p <= 1490; ++p) {
    char c[16]; snprintf(c, sizeof(c), "p %d", p);
    send(c, 800);
    const std::string* l = lastLine("S1 RUN");
    if (l && l->find("STILL") != std::string::npos) { if (first < 0) first = p; last = p; }
  }
  const int mid = (first + last) / 2;
  printf("      STILL band %d..%d us -> neutral %d (true 1472, dead zone +-9)\n", first, last, mid);
  CHECK(abs(mid - 1472) <= 1, "neutral found from the STILL band: %d us", mid);

  printf("[c] safety\n");
  send("g 400 600");
  size_t m = mark();
  send("p 1600", 2000);
  CHECK(findLine("pot left the guard band", m) && !servoAttached(6), "guard band stops the servo");
  m = mark();
  send("p 1500");
  CHECK(findLine("Refused: pot outside guard band", m) && !servoAttached(6), "restart outside guard refused");
  send("g 60 960");
  m = mark();
  send("p 1472", 16500);
  CHECK(findLine("15 s without a command", m) && !servoAttached(6), "15 s command timeout");
  send("p 1490", 300);
  m = mark();
  send("");
  CHECK(findLine("STOP: user", m) && !servoAttached(6), "empty line stops immediately");

  printf("[d] servo 2 (inverted mechanics)\n");
  send("s 2");
  send("p 1535", 20);
  CHECK(servoAttached(7) && !servoAttached(6) && g_servoPulse[7] == 1535, "servo 2 on D7 only, preloaded pulse");
  runLoop(1200);
  show(lastLine("S2 RUN"));
  CHECK(lastLine("S2 RUN")->find("MOVING") != std::string::npos, "servo 2 moves, pot A1 responds");
  send("x");
}

// =============================================================================
#elif defined(SKETCH_T08)
static const char* NAME = "T08_StepperTest";
static void scenario() {
  size_t m = mark();
  setup();
  CHECK(findLine("| AS5600 ", m) && !findLine("not found", m), "AS5600 detected");
  CHECK(!driverEnabled(), "driver disabled at start");
  m = mark();
  send("t 90");
  CHECK(findLine("Driver disabled - send 'e' first.", m) && bp.steps == 0, "move refused while disabled");
  send("e");
  CHECK(driverEnabled(), "'e' enables the TB6600");

  printf("[b] 90 deg with default gear 1 (real belt is 2:1)\n");
  uint64_t s0 = bp.steps;
  m = mark();
  send("t 90", 10);
  runUntil("Done:", m, 10000);
  show(findLine("Done:", m));
  show(findLine("effective", m));
  long done = 0; float cmd = 0, meas = 0;
  const std::string* l = findLine("Done:", m);
  if (l) sscanf(l->c_str(), "Done: %ld steps = %f deg commanded, AS5600 measured %f", &done, &cmd, &meas);
  CHECK(done == 800 && bp.steps - s0 == 800, "800 steps issued and received by the motor");
  CHECK(fabs(meas - 45) < 0.5, "AS5600 measured %.2f deg (true 45: belt 2:1 not configured yet)", meas);
  CHECK(findLine("effective steps per joint revolution: 6400", m) || findLine("effective steps per joint revolution: 639", m),
        "sketch reports the real steps/rev (6400)");
  const double dur = (lineTime("Done:", m) - lineTime("Move", m)) / 1e6;
  CHECK(dur > 2.3 && dur < 2.8, "trapezoid timing %.2f s (800 steps @400 sps, 800 sps^2 -> 2.5 s)", dur);

  printf("[c] gear 2 configured\n");
  send("g 2");
  m = mark();
  send("t 90", 10);
  runUntil("Done:", m, 10000);
  l = findLine("Done:", m);
  show(l);
  if (l) sscanf(l->c_str(), "Done: %ld steps = %f deg commanded, AS5600 measured %f", &done, &cmd, &meas);
  CHECK(fabs(meas - 90) < 0.5 && fabs(cmd - 90) < 0.1, "commanded %.2f, measured %.2f", cmd, meas);

  printf("[d] reversed DIR\n");
  send("r");
  m = mark();
  send("t 45", 10);
  runUntil("Done:", m, 10000);
  show(findLine("Done:", m));
  CHECK(findLine("direction opposite", m), "direction mismatch detected");

  printf("[e] stop / halt\n");
  send("r");
  m = mark();
  send("t 360", 2500);
  const uint64_t sBefore = bp.steps;
  send("s", 1500);
  CHECK(findLine("decelerating", m) && findLine("Done:", m), "'s' decelerates and finishes");
  const uint64_t decelSteps = bp.steps - sBefore;
  CHECK(decelSteps > 60 && decelSteps < 140, "stopping distance %llu steps (v^2/2a = 100)", (unsigned long long)decelSteps);
  m = mark();
  send("t 360", 1500);
  send("");
  const uint64_t sHalt = bp.steps;
  runLoop(500);
  CHECK(findLine("HALT", m) && bp.steps == sHalt, "empty line halts immediately");
  send("x");
  CHECK(!driverEnabled(), "'x' disables the driver");
}
#else
#error "define SKETCH_T01 .. SKETCH_T08"
#endif

int main(int argc, char** argv) {
  g_echo = argc > 1 && std::string(argv[1]) == "-v";
  printf("=== %s (host simulation) ===\n", NAME);
  scenario();
  printf("=== %s: %d passed, %d failed ===\n\n", NAME, g_pass, g_fail);
  return g_fail ? 1 : 0;
}
