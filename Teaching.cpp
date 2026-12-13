#include "Teaching.h"
#include <Arduino.h>
#include <EEPROM.h>
#include <math.h>

namespace arm {
namespace {
// Адреса 0..485 занимает калибровка прежних скетчей стенда.
constexpr int REF_ADDR = 486, FIRST_BANK = 512, BANK_BYTES = 1792;
constexpr uint16_t REF_MAGIC = 0x524b, BASE_ONLY_MAGIC = 0x424a;
// 0x544b и текущая версия используют raw=666 для открытых губок.
constexpr uint16_t FIRST_TRACK_MAGIC = 0x544b, REVERSED_GRIP_MAGIC = 0x544c, TRACK_MAGIC = 0x5453;
struct Header { uint16_t magic, generation, count, crc; };
constexpr int SENSOR_ADDR = REF_ADDR + 4, SIGN_ADDR = SENSOR_ADDR + sizeof(Reference::sensor);
constexpr int UPRIGHT_ADDR = SIGN_ADDR + sizeof(Reference::direction);
static_assert(UPRIGHT_ADDR + 1 <= FIRST_BANK, "Reference overlaps trajectory");
static_assert(sizeof(Header) + MAX_FRAMES * sizeof(RecordedFrame) <= BANK_BYTES, "Trajectory too large");
static_assert(FIRST_BANK + 2 * BANK_BYTES <= 4096, "Mega EEPROM size");

uint16_t crcByte(uint16_t crc, uint8_t byte) {
  crc ^= uint16_t(byte) << 8;
  for (uint8_t bit = 0; bit < 8; ++bit)
    crc = (crc & 0x8000) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
  return crc;
}
uint16_t crcMemory(uint16_t crc, const void *memory, uint16_t bytes) {
  const uint8_t *p = static_cast<const uint8_t *>(memory);
  while (bytes--) crc = crcByte(crc, *p++);
  return crc;
}
uint16_t referenceCrc(const Reference &r) {
  uint16_t crc = crcMemory(0xffff, r.sensor, sizeof(r.sensor));
  crc = crcMemory(crc, r.direction, sizeof(r.direction));
  return crcByte(crc, r.upright);
}
uint16_t headerCrc(const Header &h) {
  return crcMemory(crcMemory(0xffff, &h.generation, sizeof(h.generation)), &h.count, sizeof(h.count));
}
int frameAddress(int addr, uint16_t index) {
  return addr + int(sizeof(Header)) + int(index) * int(sizeof(RecordedFrame));
}
bool bankValid(int addr, Header &h) {
  EEPROM.get(addr, h);
  if ((h.magic != TRACK_MAGIC && h.magic != REVERSED_GRIP_MAGIC && h.magic != FIRST_TRACK_MAGIC) ||
      h.count < 2 || h.count > MAX_FRAMES)
    return false;
  uint16_t crc = headerCrc(h), previousMs = 0;
  for (uint16_t n = 0; n < h.count; ++n) {
    RecordedFrame f;
    EEPROM.get(frameAddress(addr, n), f);
    // Проверяем формат старых банков отдельно от рабочих ограничений. Иначе
    // вместо последней записи можно незаметно выбрать более раннюю траекторию.
    if ((n == 0 ? f.ms != 0 : f.ms <= previousMs) || f.baseTenths < 750 || f.baseTenths > 2500)
      return false;
    for (uint8_t joint : f.jointHalves) if (joint > 180) return false;
    previousMs = f.ms;
    crc = crcMemory(crc, &f, sizeof(f));
  }
  return crc == h.crc;
}
int newest(Header &h) {
  Header a, b;
  bool av = bankValid(FIRST_BANK, a), bv = bankValid(FIRST_BANK + BANK_BYTES, b);
  if (!av && !bv) return -1;
  if (bv && (!av || int16_t(b.generation - a.generation) > 0)) {
    h = b;
    return FIRST_BANK + BANK_BYTES;
  }
  h = a;
  return FIRST_BANK;
}
bool validReference(const Reference &r) {
  if (r.upright > 1) return false;
  for (uint8_t i = 0; i < 4; ++i) {
    // При zero pose расчётный ноль звена может лежать до 180° от измеренной позы.
    const float margin = (i > 0 && !r.upright) ? 182.0f : 2.0f;
    if (!inRange(i, r.sensor[i], margin) || (r.direction[i] != 1 && r.direction[i] != -1)) return false;
  }
  return true;
}
}

bool loadReference(Reference &r) {
  uint16_t magic, crc;
  EEPROM.get(REF_ADDR, magic);
  if (magic != REF_MAGIC) return false;
  Reference saved;
  EEPROM.get(REF_ADDR + 2, crc);
  EEPROM.get(SENSOR_ADDR, saved.sensor);
  EEPROM.get(SIGN_ADDR, saved.direction);
  saved.upright = EEPROM.read(UPRIGHT_ADDR);
  if (referenceCrc(saved) != crc || !validReference(saved)) return false;
  r = saved;
  return true;
}
bool storeReference(const Reference &r) {
  if (!validReference(r)) return false;
  EEPROM.update(REF_ADDR, 0);
  EEPROM.put(SENSOR_ADDR, r.sensor);
  EEPROM.put(SIGN_ADDR, r.direction);
  EEPROM.update(UPRIGHT_ADDR, r.upright);
  EEPROM.put(REF_ADDR + 2, referenceCrc(r));
  EEPROM.put(REF_ADDR, REF_MAGIC);
  Reference check;
  return loadReference(check);
}

// До полной привязки FK в той же области EEPROM хранится только ноль J1.
bool loadBaseOnly(float &angle) {
  uint16_t magic, crc;
  EEPROM.get(REF_ADDR, magic);
  if (magic != BASE_ONLY_MAGIC) return false;
  EEPROM.get(SENSOR_ADDR, angle);
  EEPROM.get(REF_ADDR + 2, crc);
  return inRange(0, angle) && crc == crcMemory(0xffff, &angle, sizeof(angle));
}

bool storeBaseOnly(float angle) {
  if (!inRange(0, angle)) return false;
  EEPROM.update(REF_ADDR, 0);
  EEPROM.put(SENSOR_ADDR, angle);
  EEPROM.put(REF_ADDR + 2, crcMemory(0xffff, &angle, sizeof(angle)));
  EEPROM.put(REF_ADDR, BASE_ONLY_MAGIC);
  float check;
  return loadBaseOnly(check) && check == angle;
}

// Encoded angles use half-degrees: 0=open, 180=closed. Hysteresis rejects sensor jitter.
static uint8_t jawState(uint8_t halves, bool first, uint8_t previous) {
  if (first) return halves >= 90 ? 180 : 0;
  if (halves >= 100) return 180;
  if (halves <= 80) return 0;
  return previous;
}

void Teaching::append(uint16_t ms, const Pose &p) {
  if ((!count && ms != 0) || (count && ms < time(count-1))) return;
  for (float angle : p.deg) if (!isfinite(angle)) return;
  if (count && frames[count-1].ms == ms) --count;
  if (count >= MAX_FRAMES) return;
  RecordedFrame &f = frames[count++];
  f.ms = ms;
  f.baseTenths = lroundf(constrain(p.deg[0], lower(0), upper(0)) * 10);
  for (uint8_t i = 1; i < AXES; ++i)
    f.jointHalves[i-1] = lroundf(constrain(p.deg[i], lower(i), upper(i)) * 2);
  f.jointHalves[GRIPPER-1] = jawState(f.jointHalves[GRIPPER-1], count == 1,
                                     count > 1 ? frames[count-2].jointHalves[GRIPPER-1] : 0);
}
Pose Teaching::pose(uint16_t n) const {
  const RecordedFrame &f = frames[n];
  Pose p = {{float(f.baseTenths) / 10.0f}};
  for (uint8_t i = 1; i < AXES; ++i) p.deg[i] = float(f.jointHalves[i-1]) * 0.5f;
  return p;
}
bool Teaching::baseInRange() const {
  for (uint16_t i = 0; i < count; ++i) {
    const uint16_t angle = frames[i].baseTenths;
    if (angle < BASE_MIN_DEG * 10 || angle > BASE_MAX_DEG * 10) return false;
  }
  return true;
}
bool Teaching::save() {
  // Пишем в другой банк. При пропадании питания load() сможет выбрать предыдущую законченную запись.
  if (count < 2 || !baseInRange()) return false;
  Header old = {};
  const int latest = newest(old);
  const int addr = latest == FIRST_BANK ? FIRST_BANK + BANK_BYTES : FIRST_BANK;
  Header h = {0, uint16_t(old.generation + 1), count, 0};
  h.crc = crcMemory(headerCrc(h), frames, count * sizeof(RecordedFrame));
  EEPROM.update(addr, 0);  // Признак готовности пишется последним.
  EEPROM.put(addr, h);
  for (uint16_t i = 0; i < count; ++i) EEPROM.put(frameAddress(addr, i), frames[i]);
  EEPROM.put(addr, TRACK_MAGIC);
  return bankValid(addr, h);
}
bool Teaching::load() {
  Header h;
  int addr = newest(h);
  if (addr < 0) return false;
  for (uint16_t i = 0; i < h.count; ++i) {
    EEPROM.get(frameAddress(addr, i), frames[i]);
    // Только версия с raw=330 при 0° требует инверсии при чтении.
    if (h.magic == REVERSED_GRIP_MAGIC)
      frames[i].jointHalves[GRIPPER-1] = 180 - frames[i].jointHalves[GRIPPER-1];
    frames[i].jointHalves[GRIPPER-1] = jawState(frames[i].jointHalves[GRIPPER-1], i == 0,
                                              i ? frames[i-1].jointHalves[GRIPPER-1] : 0);
  }
  count = h.count;
  return true;
}
}
