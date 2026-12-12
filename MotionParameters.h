#pragma once

#include <math.h>
#include <stdint.h>

namespace arm {
constexpr uint16_t CONTROL_MS = 20;
constexpr float NEMA17_SPEED_DEG_S = 54.0f;
constexpr float SERVO_SPEED_DEG_S = 60.0f;
static_assert(SERVO_SPEED_DEG_S > 0 && NEMA17_SPEED_DEG_S > 0, "Positive drive speeds required");

inline float axisSpeed(uint8_t axis) {
    return axis == 0 ? NEMA17_SPEED_DEG_S : SERVO_SPEED_DEG_S;
}

inline uint32_t axisTravelMs(uint8_t axis, float delta) {
    return static_cast<uint32_t>(ceilf(fabsf(delta) * 1000 / axisSpeed(axis)));
}
}
