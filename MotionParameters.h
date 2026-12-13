#pragma once

#include <math.h>
#include <stdint.h>
#include "Kinematics.h"

namespace arm {
// Только для регулятора и планирования после проверки датчиков. В телеметрии оставляем знак.
inline float controlAngle(float measured) { return measured < 0.0f ? 0.0f : measured; }

constexpr uint16_t CONTROL_MS = 20;
constexpr float NEMA17_SPEED_DEG_S = 54.0f;
constexpr float BASE_EDGE_SPEED_DEG_S = 20.0f;
constexpr float BASE_SLOW_ZONE_DEG = 50.0f;
constexpr float BASE_EDGE_ZONE_DEG = 20.0f;
constexpr float SERVO_SPEED_DEG_S = 60.0f;
// После выхода из зоны покоя J2–J4 наращивают сигнал не более чем на SERVO_RISE_US за такт.
constexpr float BASE_ACCEL_DEG_S2 = 450.0f;
constexpr int SERVO_RISE_US = 32;
constexpr float FOLLOW_DEG = 3.0f;
constexpr float PLAYBACK_FOLLOW_DEG = 4.0f;
constexpr float BASE_TOLERANCE_DEG = 0.5f;
constexpr float BASE_REVERSE_CHECK_DEG = 1.0f;
constexpr uint16_t BASE_CHECK_MS = 120;
constexpr float SERVO_TOLERANCE_DEG = 1.5f;
constexpr float BASE_STOP_DEG = 0.2f;
constexpr float SERVO_STOP_DEG = 0.6f;
constexpr uint16_t BOOST_DELAY_MS = 120;
// Подъём J2 в верхних 8° хода. Добавка за один интервал без продвижения и её предел.
constexpr int SHOULDER_TRIM_STEP_US = 12;
constexpr int SHOULDER_TRIM_MAX_EXTRA_US = 48;
constexpr uint16_t MAX_ADVANCE_MS = 50;
static_assert(SERVO_SPEED_DEG_S > 0 && NEMA17_SPEED_DEG_S > 0, "Positive drive speeds required");
static_assert(BASE_EDGE_SPEED_DEG_S > 0 && BASE_EDGE_SPEED_DEG_S <= NEMA17_SPEED_DEG_S &&
              BASE_SLOW_ZONE_DEG > BASE_EDGE_ZONE_DEG, "Invalid J1 speed profile");
static_assert(BASE_ACCEL_DEG_S2 > 0 && SERVO_RISE_US > 0, "Positive acceleration required");
static_assert(BOOST_DELAY_MS > 0 && SHOULDER_TRIM_STEP_US > 0 &&
              SHOULDER_TRIM_STEP_US <= SHOULDER_TRIM_MAX_EXTRA_US, "Invalid shoulder trim ramp");
static_assert(BASE_STOP_DEG < BASE_TOLERANCE_DEG && SERVO_STOP_DEG < SERVO_TOLERANCE_DEG,
              "Stop threshold must be inside the position tolerance");
static_assert(FOLLOW_DEG > SERVO_TOLERANCE_DEG && PLAYBACK_FOLLOW_DEG > SERVO_TOLERANCE_DEG,
              "Tracking window must exceed servo tolerance");

inline float positionTolerance(uint8_t axis) {
  return axis == 0 ? BASE_TOLERANCE_DEG : SERVO_TOLERANCE_DEG;
}

inline float axisSpeed(uint8_t axis) {
  return axis == 0 ? NEMA17_SPEED_DEG_S : SERVO_SPEED_DEG_S;
}

// Снижаем скорость только при подходе к соответствующей границе диапазона J1.
inline float baseSpeedLimit(float angle, int8_t direction) {
  if (!inRange(0, angle)) return BASE_EDGE_SPEED_DEG_S;
  const float room = direction > 0 ? upper(0) - angle : angle - lower(0);
  if (room >= BASE_SLOW_ZONE_DEG) return NEMA17_SPEED_DEG_S;
  if (room <= BASE_EDGE_ZONE_DEG) return BASE_EDGE_SPEED_DEG_S;
  const float t = (room - BASE_EDGE_ZONE_DEG) / (BASE_SLOW_ZONE_DEG - BASE_EDGE_ZONE_DEG);
  return BASE_EDGE_SPEED_DEG_S + t * (NEMA17_SPEED_DEG_S - BASE_EDGE_SPEED_DEG_S);
}

inline uint32_t axisTravelMs(uint8_t axis, float delta) {
  return static_cast<uint32_t>(ceilf(fabsf(delta) * 1000 / axisSpeed(axis)));
}
}
