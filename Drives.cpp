#include "Drives.h"
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#ifdef ARDUINO_ARCH_AVR
#include <util/atomic.h>
#endif

namespace arm {
namespace {
constexpr uint8_t STEP_PIN = 2, DIR_PIN = 3, ENABLE_PIN = 4;
// В четырёх строках калибровки порядок всегда J2, J3, J4, J5. Основание J1 читает AS5600.
constexpr uint8_t ADC_PIN[] = {A1, A2, A3, A4}, PWM_PIN[] = {8, 9, 10, 11};
constexpr uint8_t POT_MEDIAN_SAMPLES = 9;
constexpr uint8_t MEDIAN_INDEX = POT_MEDIAN_SAMPLES / 2;
static_assert(POT_MEDIAN_SAMPLES % 2 == 1, "Median needs an odd sample count");
// Значения raw из diag на двух физических концах хода. На J5 это открытые и закрытые губки.
constexpr int ADC_ZERO[] = {215, 215, 215, 580}, ADC_NINETY[] = {760, 800, 820, 300};
// Крайние и начальные импульсы J2–J4 (мкс). На J2 зона покоя измерена как 1410..1560 мкс.
struct ServoPulses { int16_t up, softUp, neutral, softDown, down; };
constexpr ServoPulses PWM[] = {
  {1260, 1398, 1472, 1572, 1710},
  {1280, 1390, 1472, 1554, 1690},
  {1250, 1390, 1472, 1554, 1685}
};
constexpr int SHOULDER_TRIM_UP_US = 1380, SHOULDER_TRIM_DOWN_US = 1590;
constexpr float STEPS_PER_DEG = 3200.0f / 360.0f;
constexpr float WRONG_DIRECTION_DEG = 3.0f;
// Один такт на максимальной скорости плюс допуск датчика. Это повод повторить опрос.
constexpr float BASE_SAMPLE_DELTA_DEG = NEMA17_SPEED_DEG_S * CONTROL_MS / 1000.0f + BASE_TOLERANCE_DEG;
constexpr float APPROACH_DEG = 8.0f, POT_HARD_MAX_DEG = 100.0f;
constexpr float POT_ZERO_MARGIN_DEG = 10.0f;  // Единый допуск потенциометров J2–J5.
constexpr uint16_t RETURN_TIMEOUT_MS = 2500;
constexpr uint8_t ELBOW = 2;  // J3, A2/D9.
constexpr float ELBOW_HOLD_DEG = 0.75f;  // Начать коррекцию до выхода из допуска start (1,5°).

bool nearElbowLimit(float angle) {
  return angle >= upper(ELBOW) - positionTolerance(ELBOW);
}

int shoulderLiftPulse(float angle, uint32_t withoutProgressMs) {
  // На J2 меньшая ширина импульса соответствует более быстрому подъёму.
  // Чем ближе верхний упор, тем меньше разрешённая прибавка.
  const float room = constrain((upper(SHOULDER) - angle) / APPROACH_DEG, 0.0f, 1.0f);
  const int limit = int(room * (SHOULDER_TRIM_UP_US - PWM[SHOULDER-1].up));
  const int steps = int(withoutProgressMs / BOOST_DELAY_MS);
  const int extra = min(steps * SHOULDER_TRIM_STEP_US, SHOULDER_TRIM_MAX_EXTRA_US);
  return SHOULDER_TRIM_UP_US - min(limit, extra);
}

}

void Drives::begin() {
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(PWM_PIN[ELBOW-1], LOW);
  pinMode(PWM_PIN[ELBOW-1], OUTPUT);
  release();
  Wire.begin();
  Wire.setWireTimeout(3000, true);
}

Drives::Reading Drives::readBase() {
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(0x36);
  Wire.write(0x0b);  // STATUS, RAW ANGLE high, RAW ANGLE low.
  baseTx = Wire.endTransmission(false);
  uint8_t bytes[3];
  const uint8_t requested = sizeof(bytes);
  const uint8_t received = baseTx == 0 ? Wire.requestFrom(uint8_t(0x36), requested) : 0;
  baseTimeout = Wire.getWireTimeoutFlag();
  baseRx = 0;
  while (baseRx < received && baseRx < requested) {
    const int value = Wire.read();
    if (value < 0) break;
    bytes[baseRx++] = static_cast<uint8_t>(value);
  }
  if (baseTx != 0 || received != requested || baseRx != requested || baseTimeout) {
    if (busErrors < UINT16_MAX) ++busErrors;
    return {NAN, NAN, BUS_ERROR};
  }
  const uint8_t status = bytes[0];
  const float raw = static_cast<float>(((bytes[1] & 15) << 8) | bytes[2]);
  if ((status & 0x38) != 0x20) return {raw, NAN, MAGNET_ERROR};
  float angle = BASE_START_DEG + (raw - BASE_START_RAW) * (360.0f / 4096);
  if (angle >= 360.0f) angle -= 360.0f;
  if (!inRange(0, angle, BASE_FEEDBACK_MARGIN_DEG)) return {raw, angle, ANGLE_LIMIT};
  if (angle < BASE_MIN_DEG) return {raw, angle, LOWER_MARGIN};
  if (angle > BASE_MAX_DEG) return {raw, angle, UPPER_MARGIN};
  return {raw, angle, GOOD};
}

Drives::Reading Drives::readAxis(uint8_t i) {
  if (i == 0) {
    const Reading first = readBase();
    const bool rail = first.state == ANGLE_LIMIT && (first.raw == 0 || first.raw == 4095);
    // Успешный обмен I2C ещё не подтверждает угол. Проверяем скачки в обе стороны
    // до обновления уставки и точки отсчёта WATCH, в том числе при медленном откате.
    const bool suspect = first.usable() && (active & 1) &&
        (fabsf(first.angle - measured.deg[0]) > BASE_SAMPLE_DELTA_DEG ||
         float(watch[0].direction) * (first.angle - watch[0].angle) < -BASE_TOLERANCE_DEG);
    if (!rail && first.state != BUS_ERROR && !suspect) return first;

    // Во время повторного чтения AS5600 шаги приостановлены.
    const Reading retry = readBase();
    if (!retry.usable()) return retry;
    const Reading confirm = readBase();
    if (!confirm.usable()) return confirm;
    if (fabsf(retry.angle - confirm.angle) > positionTolerance(0))
      return {confirm.raw, confirm.angle, ANGLE_JUMP};
    if (suspect) {
      if (fabsf(first.angle - confirm.angle) > BASE_TOLERANCE_DEG && baseSpikes < UINT16_MAX) ++baseSpikes;
    } else if (baseReadsRecovered < UINT16_MAX) ++baseReadsRecovered;
    return confirm;
  }
  const uint8_t k = i - 1;
  analogRead(ADC_PIN[k]);  // Первый отсчёт после переключения мультиплексора.
  uint16_t values[POT_MEDIAN_SAMPLES];
  for (uint8_t n = 0; n < POT_MEDIAN_SAMPLES; ++n) {
    const uint16_t value = analogRead(ADC_PIN[k]);
    // Обслуживаем STEP между преобразованиями АЦП только после успешного чтения J1.
    if (!badAxis && stepIntervalUs) pulse();
    uint8_t j = n;
    while (j && values[j-1] > value) { values[j] = values[j-1]; --j; }
    values[j] = value;
  }
  const float raw = values[MEDIAN_INDEX];
  if (raw <= 1 || raw >= 1022) return {raw, NAN, ADC_RAIL};
  const float angle = (raw - float(ADC_ZERO[k])) * 90.0f / float(ADC_NINETY[k] - ADC_ZERO[k]);
  if (angle < lower(i))
    return {raw, angle, angle >= lower(i) - POT_ZERO_MARGIN_DEG ? LOWER_MARGIN : ANGLE_LIMIT};
  if (angle >= POT_HARD_MAX_DEG) return {raw, angle, ANGLE_LIMIT};
  if (angle > upper(i)) return {raw, angle, UPPER_MARGIN};
  return {raw, angle, GOOD};
}

float Drives::filterAngle(uint8_t i, float angle, uint32_t now) {
  // Медиана трёх соседних циклов. Повторное чтение в том же цикле обновляет только последний замер.
  History &h = history[i-1];
  if (!h.ready || now - h.since > 3UL * CONTROL_MS) {
    h = {angle, angle, angle, now, true};
  } else {
    if (now - h.since >= CONTROL_MS) { h.a = h.b; h.b = h.c; h.since = now; }
    h.c = angle;
  }
  return constrain(h.c, fminf(h.a, h.b), fmaxf(h.a, h.b));
}

bool Drives::sample() {
  const uint32_t now = millis();
  badAxis = 0;
  for (uint8_t i = 0; i < AXES; ++i) {
    readings[i] = readAxis(i);
    if (readings[i].usable()) {
      const float angle = i ? filterAngle(i, readings[i].angle, now) : readings[i].angle;
      // Скачок A2 вниз около верхнего предела может выглядеть как запрос полного хода вверх.
      if (i == ELBOW && ((active | faultHold) & (1 << ELBOW)) &&
          nearElbowLimit(faultHold & (1 << ELBOW) ? holdPose.deg[ELBOW] : endpoint.deg[ELBOW]) &&
          measured.deg[i] >= upper(i) - APPROACH_DEG && readings[i].angle < upper(i) - APPROACH_DEG &&
          measured.deg[i] - readings[i].angle > 10.0f) readings[i].state = ANGLE_JUMP;
      else { measured.deg[i] = angle; continue; }
    }
    if (i) history[i-1].ready = false;
    // Не маскировать неисправность другой оси, пока повторяется обмен с J1.
    if (!badAxis || onlyBaseBusError()) badAxis = i + 1;
  }
  valid = badAxis == 0;
  if (valid) {
    if (!shoulderReturn && (active & (1 << SHOULDER)) && readings[SHOULDER].state == UPPER_MARGIN &&
        measured.deg[SHOULDER] > upper(SHOULDER) + 3.0f && readings[SHOULDER].angle > upper(SHOULDER) + 3.0f) {
      shoulderReturn = true;
      returnSince = millis();
    } else if (measured.deg[SHOULDER] <= upper(SHOULDER) + positionTolerance(SHOULDER)) {
      shoulderReturn = false;
    }
  }
  return valid;
}

Pose Drives::latestPose() const {
  Pose out;
  // Для потенциометров это уже медиана чтений АЦП текущего цикла.
  for (uint8_t i = 0; i < AXES; ++i) out.deg[i] = readings[i].angle;
  return out;
}

bool Drives::capturePose(Pose &out) {
  if (!sample()) return false;
  out = latestPose();
  return true;
}

uint8_t Drives::firstInvalid(uint8_t mask) const {
  for (uint8_t i = 0; i < AXES; ++i)
    if ((mask & (1 << i)) && !readings[i].usable()) return i + 1;
  return 0;
}

void Drives::printRaw() const {
  Serial.print(F("raw"));
  for (uint8_t i = 0; i < AXES; ++i) {
    Serial.print(F(" J")); Serial.print(i + 1); Serial.print('=');
    if (isfinite(readings[i].raw)) Serial.print(uint16_t(readings[i].raw));
    else Serial.print(F("--"));
  }
  Serial.println();
}

void Drives::printFeedback(uint8_t joint) {
  if (joint < 1 || joint > AXES) return;
  const uint8_t i = joint - 1;
  const Reading &r = readings[i];
  Serial.print('J'); Serial.print(joint);
  if (i == 0) Serial.print(F(" AS5600"));
  else { Serial.print(F(" A")); Serial.print(ADC_PIN[i-1] - A0); }
  Serial.print(F(" raw="));
  if (isfinite(r.raw)) Serial.print(r.raw, 2); else Serial.print(F("--"));
  Serial.print(F(" deg="));
  if (isfinite(r.angle)) Serial.print(r.angle, 1); else Serial.print(F("--"));
  if (i > 0) {
    Serial.print(F(" raw0=")); Serial.print(ADC_ZERO[i-1]);
    Serial.print(F(" raw90=")); Serial.print(ADC_NINETY[i-1]);
  } else {
    Serial.print(F(" tx=")); Serial.print(baseTx);
    Serial.print(F(" rx=")); Serial.print(baseRx); Serial.print(F("/3"));
    Serial.print(F(" timeout=")); Serial.print(baseTimeout ? 1 : 0);
    Serial.print(F(" I2C_errors=")); Serial.print(busErrors);
    if (baseSpikes) { Serial.print(F(" spikes=")); Serial.print(baseSpikes); }
    if (baseChecksRecovered) { Serial.print(F(" settled=")); Serial.print(baseChecksRecovered); }
    Serial.print(F(" recovered=")); Serial.print(baseReadsRecovered);
  }
  switch (r.state) {
    case GOOD:        Serial.println(F(" OK")); break;
    case ANGLE_LIMIT: Serial.println(F(" OUT_OF_RANGE")); break;
    case ADC_RAIL:    Serial.println(F(" ADC_RAIL")); break;
    case BUS_ERROR:   Serial.println(F(" I2C_ERROR")); break;
    case MAGNET_ERROR:Serial.println(F(" MAGNET_ERROR")); break;
    case UPPER_MARGIN:Serial.println(F(" UPPER_MARGIN")); break;
    case LOWER_MARGIN:Serial.println(F(" LOWER_MARGIN")); break;
    case ANGLE_JUMP:  Serial.println(F(" ANGLE_JUMP")); break;
  }
  if (i == SHOULDER || i == ELBOW || i == 3) {
    Serial.print(i == SHOULDER ? F("J2 D8=") : (i == ELBOW ? F("J3 D9=") : F("J4 D10=")));
    if (servo[i-1].attached()) { Serial.print(servo[i-1].readMicroseconds()); Serial.print(F("us")); }
    else Serial.print(F("OFF"));
    if (active & (1 << i)) { Serial.print(F(" target_deg=")); Serial.print(wanted.deg[i], 1); }
    Serial.print(F(" fault_hold=")); Serial.println((faultHold & (1 << i)) ? 1 : 0);
  }
  if (i == GRIPPER) {
    Serial.print(F("J5 D11="));
    if (servo[i-1].attached()) {
      Serial.print(servo[i-1].readMicroseconds()); Serial.print(F("us target_deg=")); Serial.println(wanted.deg[i], 1);
    } else Serial.println(F("OFF"));
  }
}

bool Drives::outputsEngaged() {
  return active || servo[SHOULDER-1].attached() || servo[ELBOW-1].attached();
}

void Drives::stopBaseSteps() {
  stepIntervalUs = 0;
  basePhase = RAMP;
  baseSpeed = 0;
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(ENABLE_PIN, LOW);
  watch[0].direction = 0;
}

void Drives::holdEndpoint() {
  stopBaseSteps();
  active &= ~1U;
  // После спуска удерживаем ту же точку с обычными порогами коррекции.
  descentMask = 0;
  replaying = false;
}

void Drives::pauseBase() {
  stopBaseSteps();
  pausedPose = measured;
  for (uint8_t i = 1; i < GRIPPER; ++i)
    pausedPose.deg[i] = constrain(pausedPose.deg[i], lower(i), upper(i));
}

void Drives::release() {
  stopOutputs(false);
}

void Drives::stopOnFault(uint8_t failedJoint) {
  // После отмены движения удерживаем J2/J3 по их последним достоверным показаниям.
  // Для сустава с неисправной обратной связью разрешена только нейтраль.
  const uint8_t alreadyHolding = faultHold;
  const uint8_t engaged = active | faultHold;
  stopOutputs(true);
  for (uint8_t i = SHOULDER; i <= ELBOW; ++i) {
    if (!servo[i-1].attached()) continue;
    const bool canHold = (engaged & (1 << i)) && failedJoint != i+1 && readings[i].usable();
    if (canHold) {
      faultHold |= 1 << i;
      if (!(alreadyHolding & (1 << i)))
        holdPose.deg[i] = constrain(measured.deg[i], lower(i), upper(i));
    }
    Serial.print(F("FAULT J")); Serial.print(i+1);
    Serial.println(canHold ? F(" holding position") : F(" neutral; no position hold"));
  }
}

void Drives::stopOutputs(bool keepLoadAxes) {
  replaying = false;
  descentMask = 0;
  shoulderReturn = false;
  shoulderTrim = 0;
  shoulderConfirm = 0;
  elbowAtEndpoint = false;
  elbowDriveFrames = 0;
  active = 0;
  stopBaseSteps();
  releaseJaw();
  for (uint8_t k = 0; k < GRIPPER - 1; ++k) {
    if (servo[k].attached()) {
      if (keepLoadAxes && (k == SHOULDER-1 || k == ELBOW-1)) servo[k].writeMicroseconds(PWM[k].neutral);
      else { servo[k].detach(); digitalWrite(PWM_PIN[k], LOW); }
    }
  }
  for (uint8_t i = 0; i < GRIPPER; ++i)
    if (!keepLoadAxes || !(faultHold & (1 << i))) watch[i].direction = 0;
  faultHold = 0;
}

void Drives::setEndpoint(const Pose &end, uint8_t mask, uint8_t descendingAxes, bool playback) {
  // Между приёмом новой цели и следующим тактом не выдаём шаги в старую сторону.
  if ((mask & 1) && stepIntervalUs && float(stepDirection) * (end.deg[0] - measured.deg[0]) <= 0)
    stopBaseSteps();
  replaying = playback;
  descentMask = descendingAxes & mask;
  endpoint = end;
  if (!(mask & (1 << ELBOW))) return;
  if ((descentMask & (1 << ELBOW)) || !nearElbowLimit(end.deg[ELBOW])) elbowAtEndpoint = false;
}

void Drives::releaseJaw() {
  constexpr uint8_t k = GRIPPER - 1;
  if (servo[k].attached()) {
    servo[k].detach();
    digitalWrite(PWM_PIN[k], LOW);
  }
  active &= ~(1U << GRIPPER);
}

void Drives::commandJaw(float goal) {
  Servo &jaws = servo[GRIPPER-1];
  if (jaws.attached() && wanted.deg[GRIPPER] == goal) return;
  // До первого attach() Servo ограничивает запись диапазоном 544–2400 мкс.
  // Таймер должен увидеть новый диапазон и команду вместе, без старого импульса.
  const int pulse = goal == 90 ? JAW_CLOSED_US : JAW_OPEN_US;
#ifdef ARDUINO_ARCH_AVR
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
#endif
  {
    if (!jaws.attached()) jaws.attach(PWM_PIN[GRIPPER-1], JAW_OPEN_US, JAW_CLOSED_US);
    jaws.writeMicroseconds(pulse);
  }
  wanted.deg[GRIPPER] = goal;
  active |= 1 << GRIPPER;
}

void Drives::target(const Pose &next, uint8_t mask) {
  if (mask & (1 << GRIPPER)) commandJaw(next.deg[GRIPPER]);
  for (uint8_t i = 0; i < GRIPPER; ++i) {
    if (!(mask & (1 << i))) continue;
    faultHold &= ~(1 << i);
    if (i == ELBOW && !(descentMask & (1 << ELBOW)) && nearElbowLimit(endpoint.deg[i]) &&
        atTarget(i, endpoint.deg[i], positionTolerance(i)))
      elbowAtEndpoint = true;
    wanted.deg[i] = i == ELBOW && elbowAtEndpoint ? endpoint.deg[i] : constrain(next.deg[i], lower(i), upper(i));
    if (active & (1 << i)) continue;
    watch[i].direction = 0;
    if (i != 0) {
      servo[i-1].writeMicroseconds(PWM[i-1].neutral);
      if (!servo[i-1].attached()) servo[i-1].attach(PWM_PIN[i-1]);
    }
    active |= 1 << i;
  }
}

bool Drives::checkingBase() const {
  return basePhase == CHECK || (basePhase == TRACK && stepIntervalUs &&
      float(stepDirection) * (measured.deg[0] - watch[0].angle) < -BASE_REVERSE_CHECK_DEG);
}

void Drives::pulse() {
  if (!stepIntervalUs) return;
  const uint32_t now = micros();
  if (now - lastPulse < stepIntervalUs) return;
  // Блокируем STEP уже во время чтения A1–A4, до очередного вызова регулятора.
  const float cutoff = basePhase == TRACK ? BASE_REVERSE_CHECK_DEG : WRONG_DIRECTION_DEG;
  if (float(stepDirection) * (measured.deg[0] - watch[0].angle) < -cutoff) return;
  // Не продолжать движение наружу между опросами или при застывшем показании.
  const float edge = stepDirection > 0 ? BASE_MAX_DEG : BASE_MIN_DEG;
  if (stepDirection * (edge - measured.deg[0]) <= 0 ||
      stepsSinceProgress >= stepDirection * (edge - watch[0].angle) * STEPS_PER_DEG) return;
  lastPulse = now;
  digitalWrite(DIR_PIN, stepDirection > 0 ? LOW : HIGH);
  delayMicroseconds(6);
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(6);
  digitalWrite(STEP_PIN, LOW);
  if (stepsSinceProgress < UINT16_MAX) ++stepsSinceProgress;
}

bool Drives::atTarget(uint8_t i, float goal, float tolerance) const {
  // Свежий замер и фильтр должны подтвердить цель вместе, иначе задержка фильтра скроет перелёт.
  if (!readings[i].usable()) return false;
  const float filtered = controlAngle(measured.deg[i]), fresh = controlAngle(readings[i].angle);
  if (i == GRIPPER && goal == upper(i))
    return fminf(filtered, fresh) >= goal - tolerance;
  return fabsf(goal - filtered) <= tolerance && fabsf(goal - fresh) <= tolerance;
}

bool Drives::near(const Pose &other, uint8_t mask, float tolerance) const {
  for (uint8_t i = 0; i < AXES; ++i)
    if ((mask & (1 << i)) && !atTarget(i, other.deg[i], tolerance)) return false;
  return valid;
}

bool Drives::canAdvancePlayback(const Pose &end, uint8_t mask, float tolerance) const {
  if (!valid) return false;
  for (uint8_t i = 0; i < AXES; ++i) {
    if (!(mask & (1 << i))) continue;
    const float setpoint = wanted.deg[i];
    const float fresh = controlAngle(readings[i].angle), filtered = controlAngle(measured.deg[i]);
    // В сторону реального положения задание может догонять руку. При отставании
    // или на неподвижном участке ждём, пока оба измерения войдут в окно слежения.
    if (end.deg[i] >= setpoint && fminf(filtered, fresh) < setpoint - tolerance) return false;
    if (end.deg[i] <= setpoint && fmaxf(filtered, fresh) > setpoint + tolerance) return false;
  }
  return true;
}

bool Drives::reached(const Pose &goal, uint8_t mask) const {
  for (uint8_t i = 0; i < AXES; ++i)
    if ((mask & (1 << i)) && !atTarget(i, goal.deg[i], positionTolerance(i))) return false;
  return valid;
}

bool Drives::motionResponding(uint8_t i, int8_t dir, float at, uint32_t now) {
  Watch &w = watch[i];
  const float progress = float(dir) * (at - w.angle);
  // На реверсе медиана может ещё описывать движение до включения новой команды.
  const float fresh = controlAngle(readings[i].angle);
  const float freshProgress = float(dir) * (fresh - w.angle);
  if (!dir || w.direction != dir || fminf(progress, freshProgress) >= 0.45f) {
    if (i == 0) {
      basePhase = dir && w.direction == dir ? TRACK : RAMP;
      stepsSinceProgress = 0;
    }
    const bool keepBoost = dir && w.direction == dir && w.boost;
    w = {dir, dir > 0 ? fminf(at, fresh) : fmaxf(at, fresh), now, keepBoost};
    return true;
  }
  const bool inUpperMargin = i && dir < 0 && w.angle >= upper(i) - positionTolerance(i) && at > upper(i);
  if (now - w.since >= MOTION_TIMEOUT_MS) return motionFault(i, at, now, F(" stalled"));
  if (!inUpperMargin && fmaxf(progress, freshProgress) < -WRONG_DIRECTION_DEG)
    return motionFault(i, at, now, F(" wrong direction"));
  return true;
}

bool Drives::motionFault(uint8_t i, float at, uint32_t now, const __FlashStringHelper *reason) {
  const Watch &w = watch[i];
  if (i == 0) stopBaseSteps();
  Serial.print(F("WATCH J")); Serial.print(i+1); Serial.print(reason);
  Serial.print(F(" delta_deg=")); Serial.print(at - w.angle, 1);
  Serial.print(F(" elapsed_ms=")); Serial.print(now - w.since);
  if (i == 0) {
    Serial.print(F(" from=")); Serial.print(w.angle, 1);
    Serial.print(F(" at=")); Serial.print(at, 1);
    Serial.print(F(" target=")); Serial.print(endpoint.deg[0], 1);
    Serial.print(F(" steps=")); Serial.print(long(stepDirection) * stepsSinceProgress);
  }
  Serial.println();
  return false;
}

int8_t Drives::trimShoulder(float goal, uint32_t now) {
  // Возобновляем коррекцию после трёх согласованных измерений. Отпускаем в нейтраль
  // раньше пересечения цели, чтобы инерция и шум потенциометра не меняли знак импульса.
  const float filtered = goal - measured.deg[SHOULDER], fresh = goal - readings[SHOULDER].angle;
  const float band = positionTolerance(SHOULDER);
  // Внутри допуска не требуем дожима до 0,6°, если движение уже прекратилось.
  const Watch &w = watch[SHOULDER];
  const bool settled = shoulderTrim && w.direction == shoulderTrim && now - w.since >= BOOST_DELAY_MS &&
                       atTarget(SHOULDER, goal, band);
  if (shoulderTrim && !settled && float(shoulderTrim) * filtered > SERVO_STOP_DEG &&
      float(shoulderTrim) * fresh > SERVO_STOP_DEG)
    return shoulderTrim;
  shoulderTrim = 0;
  int8_t dir = 0;
  if (filtered > band && fresh > band) dir = 1;
  if (filtered < -band && fresh < -band) dir = -1;
  if (!dir || shoulderConfirm * dir < 0) shoulderConfirm = 0;
  shoulderConfirm += dir;
  if (shoulderConfirm * dir >= 3) { shoulderTrim = dir; shoulderConfirm = 0; }
  return shoulderTrim;
}

bool Drives::driveBase(float goal, uint32_t now) {
  // Проверка по разным тактам. До неё основание уже двигалось в нужную сторону.
  // Сохраняем ток удержания и исходную отметку WATCH, новых шагов не выдаём.
  if (checkingBase()) {
    const float angle = measured.deg[0];
    const float offset = float(stepDirection) * (angle - watch[0].angle);
    if (basePhase != CHECK) {
      basePhase = CHECK;
      stepIntervalUs = 0;
      baseSpeed = 0;
      baseCheckSince = now;
      checkSamples = 0;
    }
    if (offset < -WRONG_DIRECTION_DEG && checkSamples < 0)
      return motionFault(0, angle, now, F(" wrong direction"));
    if (now - baseCheckSince >= BASE_CHECK_MS)
      return motionFault(0, angle, now, F(" unstable feedback"));
    if (offset < -BASE_TOLERANCE_DEG || offset > BASE_SAMPLE_DELTA_DEG) {
      checkSamples = offset < -WRONG_DIRECTION_DEG ? -1 : 0;
      return true;
    }
    if (checkSamples != 1 || fabsf(angle - checkAngle) > BASE_TOLERANCE_DEG) {
      checkSamples = 1;
      checkAngle = angle;
      return true;
    }
    if (baseChecksRecovered < UINT16_MAX) ++baseChecksRecovered;
    basePhase = RAMP;
  }
  const float error = goal - measured.deg[0];
  const bool continuing = stepIntervalUs && float(stepDirection) * error > 0;
  const float dead = continuing ? BASE_STOP_DEG : positionTolerance(0);
  int8_t dir = 0;
  if (error > dead) dir = 1;
  if (error < -dead) dir = -1;
  if (!motionResponding(0, dir, measured.deg[0], now)) return false;
  if (!dir) {
    stopBaseSteps();
    return true;
  }
  if (!continuing) {
    digitalWrite(ENABLE_PIN, HIGH);
    lastPulse = micros();
    stepDirection = dir;
    baseSpeed = 0;
  }
  const float requested = NEMA17_SPEED_DEG_S * constrain(fabsf(error) / FOLLOW_DEG, 0.1f, 1.0f);
  const float limit = baseSpeedLimit(measured.deg[0], dir);
  baseSpeed = fminf(fminf(requested, limit), baseSpeed + BASE_ACCEL_DEG_S2 * CONTROL_MS * 0.001f);
  stepIntervalUs = static_cast<uint32_t>(1000000.0f / (baseSpeed * STEPS_PER_DEG));
  return true;
}

int Drives::trackingPulse(uint8_t i, int8_t dir, float error, uint32_t now) {
  const ServoPulses &p = PWM[i-1];
  const int soft = dir > 0 ? p.softUp : p.softDown;
  const int full = dir > 0 ? p.up : p.down;
  // При малом отставании снижаем скорость. У тугого привода сохраняем
  // усиление до остановки, не сбрасывая контроль застревания.
  const float window = replaying ? PLAYBACK_FOLLOW_DEG : FOLLOW_DEG;
  const float dead = positionTolerance(i);
  if (error > dead && now - watch[i].since >= BOOST_DELAY_MS) watch[i].boost = true;
  float fraction = watch[i].boost ? 1.0f : constrain((error - dead) / (window - dead), 0.0f, 1.0f);
  if (i == SHOULDER) {
    const float room = dir > 0 ? upper(i) - measured.deg[i] : measured.deg[i] - lower(i);
    fraction = fminf(fraction, fmaxf(room / APPROACH_DEG, 0.0f));
  }
  int desired = soft + int(lroundf(fraction * float(full - soft)));
  const int previous = servo[i-1].readMicroseconds();
  // Сглаживаем изменения рабочего импульса. Выход в нейтраль и защитные
  // коррекции проходят отдельно и срабатывают без задержки.
  if (previous != p.neutral && error > dead && !watch[i].boost && abs(desired - previous) > 4)
    desired += (previous - desired) / 2;
  if (dir > 0) return max(desired, min(previous, soft) - SERVO_RISE_US);
  return min(desired, max(previous, soft) + SERVO_RISE_US);
}

bool Drives::driveServo(uint8_t i, float goal, uint32_t now, bool gentle) {
  const float at = controlAngle(measured.deg[i]), fresh = controlAngle(readings[i].angle), error = goal - at;
  const ServoPulses &p = PWM[i-1];
  // При уходе вниз от верхнего упора нужен плавный рабочий ход во всех режимах.
  const bool descending = (descentMask & (1 << i)) && error < 0 && !gentle && !shoulderReturn;
  const bool trimElbow = i == ELBOW && !descending && (gentle || elbowAtEndpoint ||
      (goal >= upper(i) - APPROACH_DEG && fmaxf(at, fresh) >= upper(i) - APPROACH_DEG));
  // Гистерезис действует лишь в текущем направлении. Для реверса требуется
  // полное отклонение за пределы допуска и согласие обоих измерений.
  const float dead = trimElbow ? ELBOW_HOLD_DEG : positionTolerance(i);
  const int8_t previousDir = watch[i].direction;
  const bool tracking = !gentle && !trimElbow && fabsf(goal - endpoint.deg[i]) > 0.01f;
  const float upBand = tracking && previousDir > 0 ? SERVO_STOP_DEG : dead;
  const float downBand = tracking && previousDir < 0 ? SERVO_STOP_DEG : dead;
  int8_t dir = 0;
  if (error > upBand && goal - fresh > upBand) dir = 1;
  if (error < -downBand && goal - fresh < -downBand) dir = -1;
  const bool trimShoulderHere = i == SHOULDER && (shoulderReturn ||
      (!descending && goal >= upper(i) - APPROACH_DEG && fminf(at, fresh) >= upper(i) - APPROACH_DEG));
  if (trimShoulderHere) {
    dir = trimShoulder(shoulderReturn ? upper(i) : goal, now);
    if (shoulderReturn && dir > 0) dir = 0;
  } else if (i == SHOULDER) {
    shoulderTrim = 0;
    shoulderConfirm = 0;
  }
  if (dir * previousDir < 0 && !(i == SHOULDER && shoulderReturn)) dir = 0;
  if (i == ELBOW && previousDir != dir) elbowDriveFrames = 0;
  // Контроль застревания считает и промежутки между корректирующими импульсами.
  if (!motionResponding(i, dir, at, now)) return false;
  if (trimElbow && dir) {
    // Один кадр коррекции, при отклонении более 3° — два, затем кадр нейтрали.
    const uint8_t frames = fabsf(error) > 3.0f ? 2 : 1;
    if (elbowDriveFrames >= frames) { dir = 0; elbowDriveFrames = 0; }
    else ++elbowDriveFrames;
  } else if (i == ELBOW) elbowDriveFrames = 0;
  int pulse = p.neutral;
  if (dir && trimElbow) pulse = dir > 0 ? p.up : p.down;
  else if (trimShoulderHere && dir > 0 && !gentle && goal - fmaxf(at, fresh) > dead)
    pulse = shoulderLiftPulse(fmaxf(at, fresh), now - watch[i].since);
  else if (dir && i == SHOULDER && (gentle || trimShoulderHere))
    pulse = dir > 0 ? SHOULDER_TRIM_UP_US : SHOULDER_TRIM_DOWN_US;
  else if (dir && gentle) pulse = dir > 0 ? p.softUp : p.softDown;
  else if (dir) pulse = trackingPulse(i, dir, fminf(fabsf(error), fabsf(goal - fresh)), now);
  servo[i-1].writeMicroseconds(pulse);
  return true;
}

uint8_t Drives::serviceFaultHold(uint32_t now) {
  uint8_t failedJoint = 0;
  for (uint8_t i = SHOULDER; i <= ELBOW; ++i) {
    if (!(faultHold & (1 << i))) continue;
    if (readings[i].usable() && driveServo(i, holdPose.deg[i], now, true)) continue;
    faultHold &= ~(1 << i);
    servo[i-1].writeMicroseconds(PWM[i-1].neutral);
    failedJoint = i + 1;
    Serial.print(F("ERR J")); Serial.print(i+1); Serial.println(F(" hold lost; neutral"));
  }
  return failedJoint;
}

bool Drives::regulate(uint32_t now, bool basePaused) {
  if (shoulderReturn && millis() - returnSince >= RETURN_TIMEOUT_MS) {
    badAxis = SHOULDER + 1;
    return false;
  }
  if (!basePaused && (active & 1) && !driveBase(wanted.deg[0], now)) {
    badAxis = 1;
    return false;
  }
  const Pose &setpoint = basePaused ? pausedPose : wanted;
  for (uint8_t i = 1; i < GRIPPER; ++i) {
    if (!(active & (1 << i))) continue;
    if (!driveServo(i, setpoint.deg[i], now, basePaused)) {
      badAxis = i + 1;
      return false;
    }
  }
  return true;
}
}
