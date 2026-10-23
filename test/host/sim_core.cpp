// Simulation core: virtual time, Timer3 + ISR emulation, ports, and the
// Serial / SD / Wire / EEPROM / Keypad / Servo stub implementations.
#include "Arduino.h"
#include "Servo.h"
#include "Wire.h"
#include "SD.h"
#include "EEPROM.h"
#include "Keypad.h"
#include "sim_plant.h"

// ---- provided by the plant (sim_main.cpp) -------------------------------------
int plant_analog(uint8_t pin);
void plant_step(int dir, bool driverEnabled);
void plant_update(uint32_t us);
bool plant_as5600_present();
bool plant_magnet();
uint16_t plant_as5600_raw();
void (*g_timer3Isr)(void) = nullptr;   // set by the harness to the firmware ISR
char g_keyDown = 0;
static std::multimap<uint64_t, std::function<void()>> s_events;
void sim_at(uint64_t atUs, std::function<void()> f) { s_events.emplace(atUs, std::move(f)); }

// ---- globals ---------------------------------------------------------------------
uint64_t g_simUs = 0;
HardwareSerial Serial;
TwoWire Wire;
SDClass SD;
SimFs g_fs;
EEPROMClass EEPROM;
std::deque<char> g_keyQueue;
int g_servoPulse[70];
bool g_servoAttached[70];
std::vector<std::pair<uint64_t, std::string>> g_serialLines;
bool g_echo = false;
std::mt19937 g_simRng(12345);

volatile uint8_t TCCR3A, TCCR3B, TIFR3, TIMSK3;
volatile uint16_t TCNT3, ICR3;
// Output port registers, indexed like the Arduino core (PA=1 ... PL=12).
static volatile uint8_t s_ports[13];
static volatile uint8_t s_portDummy = 0;
static uint8_t s_pins[70];

static bool s_intEnabled = true;
static bool s_inIsr = false;
static bool s_isrPending = false;
static uint8_t s_tickFrac = 0;
static uint32_t s_plantAcc = 0;
static uint64_t s_txDrainUs = 0;
static std::string s_lineBuf;
uint64_t g_isrCount = 0;

static void fireIsr() {
  s_inIsr = true;
  const bool prev = s_intEnabled;
  s_intEnabled = false;
  g_isrCount++;
  if (g_timer3Isr) g_timer3Isr();
  s_intEnabled = prev;
  s_inIsr = false;
}

static void servicePending() {
  if (s_isrPending && s_intEnabled && !s_inIsr) {
    s_isrPending = false;
    fireIsr();
  }
}

static void timerTick() {
  if ((TCCR3B & 0x07) == 0) return;
  if (TCNT3 >= ICR3) {
    TCNT3 = 0;
    if (TIMSK3 & _BV(ICIE3)) {
      if (s_intEnabled && !s_inIsr) fireIsr();
      else s_isrPending = true;
    }
  } else {
    TCNT3 = TCNT3 + 1;
  }
  servicePending();
}

void sim_consume(uint32_t us) {
  while (us--) {
    g_simUs++;
    if (++s_tickFrac >= 4) { s_tickFrac = 0; timerTick(); } // clk/64 = 4 us per tick
    if (++s_plantAcc >= 250) { s_plantAcc = 0; plant_update(250); }
    while (!s_events.empty() && s_events.begin()->first <= g_simUs) {
      auto f = s_events.begin()->second;
      s_events.erase(s_events.begin());
      f();
    }
  }
}

SimSREG SREG;
SimSREG::operator uint8_t() const { return s_intEnabled ? 0x80 : 0x00; }
SimSREG& SimSREG::operator=(uint8_t v) {
  s_intEnabled = (v & 0x80) != 0;
  servicePending();
  return *this;
}
void cli() { s_intEnabled = false; }
void sei() { s_intEnabled = true; servicePending(); }

uint32_t millis() { sim_consume(1); return (uint32_t)(g_simUs / 1000); }
uint32_t micros() { sim_consume(1); return (uint32_t)g_simUs; }
void delay(uint32_t ms) { sim_consume(ms * 1000); }
void delayMicroseconds(unsigned int us) { sim_consume(us); }
int analogRead(uint8_t pin) { sim_consume(112); return plant_analog(pin); }
void pinMode(uint8_t, uint8_t) { sim_consume(2); }

// Arduino Mega 2560 pin -> port / bit (D0..D53; analog pins are not outputs here).
enum { PA = 1, PB, PC, PD, PE, PF, PG, PH, PJ = 10, PK, PL };
static const uint8_t kPinPort[54] = {
  PE, PE, PE, PE, PG, PE, PH, PH, PH, PH,   // D0..D9
  PB, PB, PB, PB, PJ, PJ, PH, PH, PD, PD,   // D10..D19
  PD, PD, PA, PA, PA, PA, PA, PA, PA, PA,   // D20..D29
  PC, PC, PC, PC, PC, PC, PC, PC, PD, PG,   // D30..D39
  PG, PG, PL, PL, PL, PL, PL, PL, PL, PL,   // D40..D49
  PB, PB, PB, PB };                         // D50..D53
static const uint8_t kPinBit[54] = {
  0, 1, 4, 5, 5, 3, 3, 4, 5, 6,
  4, 5, 6, 7, 1, 0, 1, 0, 3, 2,
  1, 0, 0, 1, 2, 3, 4, 5, 6, 7,
  7, 6, 5, 4, 3, 2, 1, 0, 7, 2,
  1, 0, 7, 6, 5, 4, 3, 2, 1, 0,
  3, 2, 1, 0 };
uint8_t digitalPinToPort(uint8_t pin) { return pin < 54 ? kPinPort[pin] : 0; }
uint8_t digitalPinToBitMask(uint8_t pin) { return pin < 54 ? (uint8_t)(1u << kPinBit[pin]) : 0; }
volatile uint8_t* portOutputRegister(uint8_t port) { return (port >= 1 && port <= 12) ? &s_ports[port] : &s_portDummy; }

// Output level of a pin as the port register holds it (port writes from the
// step ISR included).
int sim_pin_level(uint8_t pin) {
  return pin < 54 && (s_ports[kPinPort[pin]] & digitalPinToBitMask(pin)) ? 1 : 0;
}
// TB6600 wired common cathode on PUL+ = D5, DIR+ = D6, ENA+ = D7: ENA HIGH = off.
bool sim_driver_enabled() { return sim_pin_level(SIM_PIN_ENA) == 0; }

void digitalWrite(uint8_t pin, uint8_t val) {
  sim_consume(4);
  if (pin < 54) {
    // Sketches that bit-bang STEP with digitalWrite: rising edge = one step.
    if (pin == SIM_PIN_STEP && val && !sim_pin_level(SIM_PIN_STEP))
      plant_step(sim_pin_level(SIM_PIN_DIR) ? +1 : -1, sim_driver_enabled());
    const bool prev = s_intEnabled;           // real digitalWrite is interrupt-safe
    s_intEnabled = false;
    volatile uint8_t& port = s_ports[kPinPort[pin]];
    if (val) port = port | digitalPinToBitMask(pin);
    else port = port & (uint8_t)~digitalPinToBitMask(pin);
    s_intEnabled = prev;
  }
  s_pins[pin] = val;
}
int digitalRead(uint8_t pin) { return s_pins[pin]; }

// Called from the step ISR between STEP high and STEP low. The TB6600's
// optocoupler inputs ignore pulses shorter than 2.5 us (40 cycles at 16 MHz).
long g_shortPulses = 0;
void sim_delay_cycles(unsigned long n) {
  if (sim_pin_level(SIM_PIN_STEP)) {
    if (n + 8 < 40) g_shortPulses++;           // + the cycles before the delay
    else plant_step(sim_pin_level(SIM_PIN_DIR) ? +1 : -1, sim_driver_enabled());
  }
  sim_consume((n + 15) / 16);
}

char* dtostrf(double v, signed char width, unsigned char prec, char* buf) {
  sprintf(buf, "%*.*f", width, prec, v);
  return buf;
}
char* ultoa(unsigned long v, char* buf, int) { sprintf(buf, "%lu", v); return buf; }
char* sim_strtok_r(char* s, const char* delim, char** save) {
  if (!s) s = *save;
  if (!s) return nullptr;
  s += strspn(s, delim);
  if (!*s) { *save = s; return nullptr; }
  char* e = s + strcspn(s, delim);
  if (*e) { *e = 0; *save = e + 1; } else *save = e;
  return s;
}

// ---- Serial: 115200 baud, 64-byte TX buffer (blocks when full) -----------------
size_t HardwareSerial::write(uint8_t c) {
  const uint64_t now = g_simUs;
  if (s_txDrainUs < now) s_txDrainUs = now;
  s_txDrainUs += 87;
  const uint64_t queued = (s_txDrainUs - now) / 87;
  if (queued > 64) sim_consume((uint32_t)((queued - 64) * 87));
  if (c == '\n') {
    g_serialLines.push_back({g_simUs, s_lineBuf});
    if (g_echo) printf("    [%9.3f] %s\n", g_simUs / 1e6, s_lineBuf.c_str());
    s_lineBuf.clear();
  } else if (c != '\r') {
    s_lineBuf += (char)c;
  }
  return 1;
}

// ---- Wire + AS5600 -------------------------------------------------------------------
uint8_t TwoWire::endTransmission(bool) {
  sim_consume(250);
  if (addr_ != 0x36 || !plant_as5600_present()) return 2;
  if (txLen_ >= 1) reg_ = tx_[0];
  return 0;
}
uint8_t TwoWire::requestFrom(uint8_t addr, uint8_t n) {
  sim_consume(100 + 90u * n);
  rxLen_ = rxPos_ = 0;
  if (addr != 0x36 || !plant_as5600_present()) return 0;
  const uint16_t raw = plant_as5600_raw();
  for (uint8_t i = 0; i < n && i < sizeof(rx_); ++i) {
    const uint8_t r = (uint8_t)(reg_ + i);
    uint8_t v = 0;
    if (r == 0x0B) v = plant_magnet() ? 0x20 : 0x10;
    else if (r == 0x0C) v = (uint8_t)(raw >> 8);
    else if (r == 0x0D) v = (uint8_t)(raw & 0xFF);
    else if (r == 0x1A) v = 128;
    rx_[rxLen_++] = v;
  }
  return n;
}

// ---- SD ------------------------------------------------------------------------------
static std::string norm(const char* p) {
  std::string s(p ? p : "");
  while (!s.empty() && s[0] == '/') s.erase(0, 1);
  for (auto& ch : s) ch = (char)toupper((unsigned char)ch);
  return s;
}

bool SDClass::begin(uint8_t) {
  sim_consume(g_fs.present ? 30000 : 400000);
  return g_fs.present && !g_fs.initFails;
}

// ---- SPI: raw card protocol for low-level probes --------------------------------------
#include "SPI.h"
SPIClass SPI;
bool g_spiLoopback = false;
static int s_spiIdx = 0;
uint8_t sim_spi_transfer(uint8_t b) {
  sim_consume(4);
  if (g_spiLoopback) return b;
  if (sim_pin_level(53)) { s_spiIdx = 0; return 0xFF; }   // card deselected (CS = D53)
  if (!g_fs.present) return 0xFF;
  return (++s_spiIdx == 8) ? 0x01 : 0xFF;             // R1 "idle" after CMD0
}
File SDClass::open(const char* path, uint8_t mode) {
  sim_consume(1500);
  if (!g_fs.present) return File();
  const std::string n = norm(path);
  if (n.empty()) return File("/", mode, true);
  if (!(mode & 0x02)) {
    if (!g_fs.files.count(n)) return File();
    return File(n, mode, false);
  }
  g_fs.files[n];
  return File(n, mode, false);
}
bool SDClass::exists(const char* path) {
  sim_consume(400);
  return g_fs.present && g_fs.files.count(norm(path)) > 0;
}
bool SDClass::remove(const char* path) {
  sim_consume(1500);
  if (!g_fs.present) return false;
  return g_fs.files.erase(norm(path)) > 0;
}

size_t File::write(const uint8_t* b, size_t n) {
  if (!open_ || dir_ || !(mode_ & 0x02) || !g_fs.present) { setWriteError(); return 0; }
  if (g_fs.writeBudget >= 0) {
    if ((long)n > g_fs.writeBudget) { g_fs.writeBudget = 0; setWriteError(); return 0; }
    g_fs.writeBudget -= (long)n;
  }
  std::string& s = g_fs.files[name_];
  const size_t before = s.size();
  s.append(reinterpret_cast<const char*>(b), n);
  pos_ = (uint32_t)s.size();
  sim_consume((uint32_t)(n * 2));
  if (before / 512 != s.size() / 512) {
    sim_consume(1500);
    std::uniform_real_distribution<double> u(0, 1);
    if (u(g_simRng) < g_fs.spikeProb) sim_consume(g_fs.spikeUs);
  }
  return n;
}
int File::read() {
  if (!open_ || dir_ || !g_fs.present) return -1;
  auto it = g_fs.files.find(name_);
  if (it == g_fs.files.end() || pos_ >= it->second.size()) return -1;
  if (pos_ % 512 == 0) sim_consume(1000);
  sim_consume(3);
  return (uint8_t)it->second[pos_++];
}
int File::read(void* buf, uint16_t n) {
  uint8_t* p = static_cast<uint8_t*>(buf);
  int k = 0;
  while (k < n) {
    const int c = read();
    if (c < 0) break;
    p[k++] = (uint8_t)c;
  }
  return k == 0 && n > 0 ? -1 : k;
}
int File::available() { return (int)(size() - pos_); }
bool File::seek(uint32_t p) {
  sim_consume(200);
  if (!open_ || p > size()) return false;
  pos_ = p;
  return true;
}
uint32_t File::size() const {
  auto it = g_fs.files.find(name_);
  return it == g_fs.files.end() ? 0 : (uint32_t)it->second.size();
}
void File::flush() {
  sim_consume(3000);
  if (!g_fs.present && open_ && (mode_ & 0x02)) setWriteError();
}
File File::openNextFile() {
  if (!dir_ || dirIdx_ >= g_fs.files.size()) return File();
  auto it = g_fs.files.begin();
  std::advance(it, dirIdx_++);
  return File(it->first, FILE_READ, false);
}

// ---- reset for a simulated power cycle ------------------------------------------------
void sim_hw_reset() {
  for (int i = 0; i < 70; ++i) { g_servoAttached[i] = false; g_servoPulse[i] = 0; s_pins[i] = 0; }
  TCCR3A = TCCR3B = TIFR3 = TIMSK3 = 0;
  TCNT3 = 0;
  ICR3 = 0;
  for (auto& p : s_ports) p = 0;   // pins high-Z -> treat as LOW
  s_intEnabled = true;
  s_isrPending = false;
  Serial.in.clear();
  g_keyQueue.clear();
}
