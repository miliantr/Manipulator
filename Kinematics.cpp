#include "Kinematics.h"
#include <math.h>

namespace arm {
// Размеры в мм: стол → ось плеча → ось локтя → ось кисти → центр захвата.
constexpr float HEIGHT = 50, UPPER_ARM = 85, FOREARM = 85, TOOL = 110;
constexpr float RAD = 0.01745329252f;

float lower(uint8_t i) { return i == 0 ? BASE_MIN_DEG : 0; }
float upper(uint8_t i) { return i == 0 ? BASE_MAX_DEG : 90; }
bool inRange(uint8_t i, float v, float margin) {
  return v >= lower(i) - margin && v <= upper(i) + margin;
}

static float wrap(float a) {
  return a - 360.0f * floorf((a + 180.0f) / 360.0f);
}

void setMeasuredPitches(Reference &ref, const Pose &pose, const float pitch[3]) {
  // Все три замера отсчитываются от горизонта; J3 и J4 в модели относительные.
  ref.upright = 0;
  float previous = 0;
  for (uint8_t k = 0; k < 3; ++k) {
    const float jointAngle = wrap(pitch[k] - previous);
    ref.sensor[k+1] = pose.deg[k+1] - float(ref.direction[k+1]) * jointAngle;
    previous = pitch[k];
  }
}

static float modelAngle(uint8_t i, const Pose &p, const Reference &r) {
  float angle = float(r.direction[i]) * (p.deg[i] - r.sensor[i]);
  return angle + ((i == 1 && r.upright) ? 90.0f : 0.0f);
}

void linkPositions(const Pose &p, const Reference &r, Tool points[AXES]) {
  // Углы датчиков относятся к суставам. Складываем их, чтобы получить наклон каждого звена к горизонту.
  const float yaw = modelAngle(0, p, r) * RAD;
  const float a = modelAngle(1, p, r) * RAD;
  const float b = a + modelAngle(2, p, r) * RAD;
  const float c = b + modelAngle(3, p, r) * RAD;
  const float angles[] = {a, b, c};
  const float lengths[] = {UPPER_ARM, FOREARM, TOOL};
  const float xAxis = cosf(yaw), yAxis = sinf(yaw);
  points[0] = {0, 0, 0};
  points[1] = {0, 0, HEIGHT};
  float reach = 0, height = HEIGHT;
  for (uint8_t i = 0; i < 3; ++i) {
    reach += lengths[i] * cosf(angles[i]);
    height += lengths[i] * sinf(angles[i]);
    points[i + 2] = {reach * xAxis, reach * yAxis, height};
  }
}

Tool forward(const Pose &p, const Reference &r) {
  Tool points[AXES];
  linkPositions(p, r, points);
  return points[GRIPPER];
}
namespace {
// Координаты в плоскости звеньев, относительно оси плеча (мм).
struct PlanePoint { float radial, height; };

// Варианты сравниваем в шкале датчиков. J5 не участвует в геометрии.
struct PositionSearch {
  const Tool &goal;
  const Pose &current;
  const Reference &ref;
  Pose &answer;
  float bestCost;

  float sensorAngle(uint8_t axis, float modelDeg) const {
    return current.deg[axis] + float(ref.direction[axis]) * wrap(modelDeg - modelAngle(axis, current, ref));
  }

  void consider(float base, float shoulder, float elbow, float wrist) {
    Pose candidate = {{base, sensorAngle(1, shoulder / RAD), sensorAngle(2, elbow / RAD),
                       sensorAngle(3, wrist / RAD), current.deg[GRIPPER]}};
    float cost = 0;
    for (uint8_t i = 0; i < GRIPPER; ++i) {
      if (!inRange(i, candidate.deg[i], 0.01f)) return;
      candidate.deg[i] = fmaxf(lower(i), fminf(upper(i), candidate.deg[i]));
      const float delta = candidate.deg[i] - current.deg[i];
      cost += delta * delta;
    }
    if (cost >= bestCost) return;
    const Tool check = forward(candidate, ref);
    const float dx = check.x-goal.x, dy = check.y-goal.y, dz = check.z-goal.z;
    if (dx*dx + dy*dy + dz*dz > 0.15f*0.15f) return;
    bestCost = cost;
    answer = candidate;
  }

  // При выбранном угле одного сустава остаётся треугольник с двумя известными звеньями.
  // Если фиксируем локоть или кисть, складываем соседние звенья в один вектор.
  void solvePair(float base, PlanePoint point, uint8_t fixed, float q) {
    float first = UPPER_ARM, second = TOOL, offset = 0;
    const float cs = cosf(q), sn = sinf(q);
    if (fixed == 1) {
      point.radial -= UPPER_ARM * cs;
      point.height -= UPPER_ARM * sn;
      first = FOREARM;
    } else if (fixed == 2) {
      first = hypotf(UPPER_ARM + FOREARM*cs, FOREARM*sn);
      if (first < 0.0001f) return;  // Когда звенья сложены, ту же позу проверяет ветвь плеча/кисти.
      offset = atan2f(FOREARM*sn, UPPER_ARM + FOREARM*cs);
    } else {
      second = hypotf(FOREARM + TOOL*cs, TOOL*sn);
      offset = atan2f(TOOL*sn, FOREARM + TOOL*cs);
    }
    const float distanceSquared = point.radial * point.radial + point.height * point.height;
    const float cosine = (distanceSquared - first*first - second*second) / (2*first*second);
    if (fabsf(cosine) > 1.00002f) return;
    const float bend = acosf(fmaxf(-1, fminf(1, cosine)));
    const float line = atan2f(point.height, point.radial);
    const float skew = atan2f(second*sinf(bend), first + second*cosf(bend));
    // При почти прямых звеньях проверяем и точно прямую ветвь с той же проверкой FK.
    const uint8_t count = cosine >= 0.99999f && bend > 0 ? 3 : 2;
    const int8_t signs[] = {1, -1, 0};
    for (uint8_t i = 0; i < count; ++i) {
      const float a = line - float(signs[i])*skew, b = float(signs[i])*bend;
      if (fixed == 1) consider(base, q, a-q, b);
      else if (fixed == 2) consider(base, a-offset, q, b+offset-q);
      else consider(base, a, b-offset, q);
    }
  }

  void searchPlane(float yawDeg, const PlanePoint &point) {
    const float base = sensorAngle(0, yawDeg);
    if (!inRange(0, base, 0.01f)) return;
    for (uint8_t axis = 1; axis <= 3; ++axis) {
      const float now = modelAngle(axis, current, ref);
      // Концы допустимого интервала ориентаций лежат на ограничителе или в особом положении локтя.
      // Текущий угол и середина диапазона дают дополнительные решения ближе к исходной позе.
      const float choices[] = {current.deg[axis], lower(axis), upper(axis), (lower(axis)+upper(axis))/2};
      for (uint8_t i = 0; i < 4; ++i) {
        if (i && fabsf(choices[i]-choices[0]) < 0.0001f) continue;
        const float q = now + float(ref.direction[axis]) * (choices[i]-current.deg[axis]);
        solvePair(base, point, axis, q*RAD);
      }
    }
    for (int16_t q = 0; q <= 180; q += 180) {
      if (inRange(2, sensorAngle(2, float(q)))) solvePair(base, point, 2, float(q)*RAD);
    }
  }
};
}  // namespace

IkResult solvePosition(const Tool &goal, const Pose &current, const Reference &ref, Pose &answer) {
  if (!isfinite(goal.x) || !isfinite(goal.y) || !isfinite(goal.z) || goal.z < 0)
    return IkResult::InvalidTarget;
  const Tool here = forward(current, ref);
  bool legal = true;
  for (uint8_t i = 0; i < GRIPPER; ++i) legal = legal && inRange(i, current.deg[i]);
  if (legal && fabsf(goal.x-here.x) <= 0.0501f && fabsf(goal.y-here.y) <= 0.0501f &&
      fabsf(goal.z-here.z) <= 0.0501f) {
    answer = current;  // В том числе при копировании округлённых координат из pos.
    return IkResult::Solved;
  }
  const float radius = hypotf(goal.x, goal.y), height = goal.z - HEIGHT;
  if (hypotf(radius, height) > UPPER_ARM + FOREARM + TOOL + 0.01f) return IkResult::OutsideReach;
  PositionSearch search = {goal, current, ref, answer, INFINITY};
  const float currentYaw = modelAngle(0, current, ref);
  if (radius <= 0.075f)
    search.searchPlane(currentYaw, {goal.x*cosf(currentYaw*RAD) + goal.y*sinf(currentYaw*RAD), height});
  if (radius > 0) {
    const float yaw = atan2f(goal.y, goal.x) / RAD;
    search.searchPlane(yaw, {radius, height});
    search.searchPlane(yaw + 180, {-radius, height});
  }
  return isfinite(search.bestCost) ? IkResult::Solved : IkResult::JointLimits;
}
}
