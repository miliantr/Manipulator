#pragma once

#include "Kinematics.h"

namespace arm {
constexpr uint16_t SAMPLE_MS = 200;
constexpr uint16_t MAX_FRAMES = 220;  // 43,8 с между первым и последним отсчётами.
// ms от начала записи, J1 в десятых градуса, J2..J5 в шагах по 0,5°. Формат хранится в EEPROM.
struct RecordedFrame { uint16_t ms, baseTenths; uint8_t jointHalves[4]; };
static_assert(sizeof(RecordedFrame) == 8, "EEPROM frame size");
class Teaching {
public:
  uint16_t count = 0;
  void append(uint16_t ms, const Pose &pose);
  Pose pose(uint16_t index) const;
  bool baseInRange() const;
  uint16_t time(uint16_t index) const { return frames[index].ms; }
  bool save();
  bool load();
private:
  RecordedFrame frames[MAX_FRAMES];
};
bool loadReference(Reference &ref);
bool storeReference(const Reference &ref);
bool loadBaseOnly(float &angle);
bool storeBaseOnly(float angle);
}
