#pragma once

#include <stdint.h>

namespace arm {
// J1 основание, J2 плечо, J3 локоть, J4 кисть, J5 раскрытие губок.
constexpr uint8_t AXES = 5;
// Бит 0 соответствует J1. ALL_AXES включает губки, ARM_AXES описывает только позу центра захвата.
constexpr uint8_t ALL_AXES = 0x1f;
constexpr uint8_t ARM_AXES = 0x0f;
constexpr uint8_t GRIPPER = 4;
// Откат из-за натяжения проводов наблюдался при 106,2° и 238,3°.
// Дополнительный диапазон датчика нужен только для возврата к рабочим углам.
constexpr int BASE_MIN_DEG = 112, BASE_MAX_DEG = 232;
constexpr int BASE_FEEDBACK_MARGIN_DEG = 5;
struct Pose { float deg[AXES]; };       // Углы в системе датчиков.
struct Tool { float x, y, z; };         // Центр захвата, мм.
struct Reference {
  float sensor[4];       // Нули в шкале датчиков; у звеньев могут быть расчётными.
  int8_t direction[4];   // Знак изменения датчика при положительном вращении.
  uint8_t upright;       // 1 добавляет плечу 90° для zero up. Для zero flat и zero pose здесь 0.
};

float lower(uint8_t axis);
float upper(uint8_t axis);
bool inRange(uint8_t axis, float value, float margin = 0);
void setMeasuredPitches(Reference &ref, const Pose &pose, const float pitch[3]);
void linkPositions(const Pose &pose, const Reference &ref, Tool points[AXES]);
Tool forward(const Pose &pose, const Reference &ref);
enum class IkResult : uint8_t { Solved, InvalidTarget, OutsideReach, JointLimits };
IkResult solvePosition(const Tool &goal, const Pose &current, const Reference &ref, Pose &answer);
}
