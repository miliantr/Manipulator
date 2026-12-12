#include "Drives.h"
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

namespace arm {
namespace {
constexpr uint8_t STEP_PIN = 2, DIR_PIN = 3, ENABLE_PIN = 4;
// В четырёх строках калибровки порядок всегда J2, J3, J4, J5. Основание J1 читает AS5600.
constexpr uint8_t ADC_PIN[] = {A1, A2, A3, A4}, PWM_PIN[] = {8, 9, 10, 11};
constexpr uint8_t POT_MEDIAN_SAMPLES = 9;
// Значения raw из diag на двух физических концах хода. На J5 это открытые и закрытые губки.
constexpr int ADC_ZERO[] = {215, 215, 215, 580}, ADC_NINETY[] = {760, 800, 820, 300};
// Импульсы в мкс задают направление хода. Столбцы увеличивают угол, дают нейтраль или уменьшают угол.
// На J5 закрытию соответствует уменьшение raw A4 и увеличение логического угла.
constexpr int16_t PWM_US[3][3] = {{1260,1472,1710}, {1280,1472,1690}, {1250,1472,1685}};
constexpr float STEPS_PER_DEG = 3200.0f / 360.0f;
constexpr float APPROACH_DEG = 8.0f, POT_HARD_MAX_DEG = 100.0f;
constexpr float JAW_OPEN_FEEDBACK_MARGIN_DEG = 5.0f;
constexpr uint16_t RETURN_TIMEOUT_MS = 2500;
constexpr uint8_t ELBOW = 2;  // J3, A2/D9.
constexpr float ELBOW_HOLD_DEG = 0.75f;  // Начать коррекцию до выхода из допуска start (1,5°).

bool nearElbowLimit(float angle) {
  return angle >= upper(ELBOW) - positionTolerance(ELBOW);
}

// Измеренная зона покоя J2 — 1410..1560 мкс. Мягкий ход остаётся за её краем.
int shoulderPulse(int8_t dir, float angle, bool returning, float trackingRoom) {
  const float gentle = dir > 0 ? 1380.0f : 1590.0f;
  const float full = PWM_US[SHOULDER-1][1-dir];
  const float room = dir > 0 ? upper(SHOULDER) - angle : angle - lower(SHOULDER);
  const float fraction = returning ? 0 : constrain(fminf(room, trackingRoom) / APPROACH_DEG, 0.0f, 1.0f);
  return static_cast<int>(lroundf(gentle + fraction * (full - gentle)));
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
  return {raw, angle, inRange(0, angle, 2.0f) ? GOOD : ANGLE_LIMIT};
}

Drives::Reading Drives::readAxis(uint8_t i) {
  if (i == 0) {
    const Reading first = readBase();
    const bool rail = first.state == ANGLE_LIMIT && (first.raw == 0 || first.raw == 4095);
    if (!rail && first.state != BUS_ERROR) return first;

    // No STEP pulses during these bounded reads. Never substitute a cached angle.
    const Reading retry = readBase();
    if (!retry.usable()) return retry;
    const Reading confirm = readBase();
    if (!confirm.usable()) return confirm;
    if (fabsf(retry.angle - confirm.angle) > positionTolerance(0))
      return {confirm.raw, confirm.angle, ANGLE_JUMP};
    if (baseReadsRecovered < UINT16_MAX) ++baseReadsRecovered;
    return confirm;
  }
  const uint8_t k = i - 1;
  analogRead(ADC_PIN[k]);  // Первый отсчёт после переключения мультиплексора.
  uint16_t values[POT_MEDIAN_SAMPLES];
  for (uint8_t n = 0; n < POT_MEDIAN_SAMPLES; ++n) {
    const uint16_t value = analogRead(ADC_PIN[k]);
    uint8_t j = n;
    while (j && values[j-1] > value) { values[j] = values[j-1]; --j; }
    values[j] = value;
  }
  const float raw = values[POT_MEDIAN_SAMPLES / 2];  // Медиана отсчётов АЦП в текущем цикле.
  if (raw <= 1 || raw >= 1022) return {raw, NAN, ADC_RAIL};
  const float angle = (raw - float(ADC_ZERO[k])) * 90.0f / float(ADC_NINETY[k] - ADC_ZERO[k]);
  if (i == GRIPPER && angle < lower(i))
    return {raw, angle, angle >= lower(i) - JAW_OPEN_FEEDBACK_MARGIN_DEG ? LOWER_MARGIN : ANGLE_LIMIT};
  if (angle >= POT_HARD_MAX_DEG) return {raw, angle, ANGLE_LIMIT};
  if (angle > upper(i)) return {raw, angle, UPPER_MARGIN};
  if (inRange(i, angle, 2.0f)) return {raw, angle, GOOD};
  return {raw, angle, ANGLE_LIMIT};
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
          nearElbowLimit(faultHold & (1 << ELBOW) ? holdPose.deg[ELBOW] : elbowEndpoint) &&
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
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(ENABLE_PIN, LOW);
  watch[0].direction = 0;
}

void Drives::releaseBase() {
  stopBaseSteps();
  active &= ~1U;
}

void Drives::pauseBase() {
  stopBaseSteps();
  pausedPose = measured;
  pausedPose.deg[GRIPPER] = wanted.deg[GRIPPER];
  for (uint8_t i = 1; i < AXES; ++i)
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
  teachDescentMask = 0;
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
      if (keepLoadAxes && (k == SHOULDER-1 || k == ELBOW-1)) servo[k].writeMicroseconds(PWM_US[k][1]);
      else { servo[k].detach(); digitalWrite(PWM_PIN[k], LOW); }
    }
  }
  for (uint8_t i = 0; i < AXES; ++i)
    if (!keepLoadAxes || !(faultHold & (1 << i))) watch[i].direction = 0;
  faultHold = 0;
}

void Drives::setEndpoint(const Pose &end, uint8_t mask, uint8_t descendingTeachAxes, bool playback) {
  replaying = playback;
  teachDescentMask = descendingTeachAxes & mask;
  if (!(mask & (1 << ELBOW))) return;
  elbowEndpoint = end.deg[ELBOW];
  if ((teachDescentMask & (1 << ELBOW)) || !nearElbowLimit(elbowEndpoint)) elbowAtEndpoint = false;
}

void Drives::releaseJaw() {
  constexpr uint8_t k = GRIPPER - 1;
  if (servo[k].attached()) {
    servo[k].detach();
    digitalWrite(PWM_PIN[k], LOW);
  }
  active &= ~(1U << GRIPPER);
}

void Drives::target(const Pose &next, uint8_t mask) {
  for (uint8_t i = 0; i < AXES; ++i) {
    if (!(mask & (1 << i))) continue;
    faultHold &= ~(1 << i);
    if (i == ELBOW && !(teachDescentMask & (1 << ELBOW)) && nearElbowLimit(elbowEndpoint) &&
        atTarget(i, elbowEndpoint, positionTolerance(i)))
      elbowAtEndpoint = true;
    wanted.deg[i] = i == ELBOW && elbowAtEndpoint ? elbowEndpoint : constrain(next.deg[i], lower(i), upper(i));
    if (i == GRIPPER) {
      const int16_t pulseUs = wanted.deg[i] == 90 ? JAW_CLOSED_US : JAW_OPEN_US;
      Servo &jaws = servo[i-1];
      if (!jaws.attached() || pulseUs != lastJawPulseUs) {
        // Записываем новое направление до подключения D11, чтобы первый импульс
        // после отключения не повторил предыдущую команду.
        jaws.writeMicroseconds(pulseUs);
        if (!jaws.attached()) jaws.attach(PWM_PIN[i-1], JAW_OPEN_US, JAW_CLOSED_US);
        lastJawPulseUs = pulseUs;
        watch[i].direction = 0;
      }
    }
    if (active & (1 << i)) continue;
    watch[i].direction = 0;
    if (i != 0 && i != GRIPPER) {
      servo[i-1].writeMicroseconds(PWM_US[i-1][1]);
      if (!servo[i-1].attached()) servo[i-1].attach(PWM_PIN[i-1]);
    }
    active |= 1 << i;
  }
}

void Drives::pulse() {
  if (!stepIntervalUs) return;
  const uint32_t now = micros();
  if (now - lastPulse < stepIntervalUs) return;
  lastPulse = now;
  digitalWrite(DIR_PIN, stepDirection > 0 ? LOW : HIGH);
  delayMicroseconds(6);
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(6);
  digitalWrite(STEP_PIN, LOW);
}

bool Drives::atTarget(uint8_t i, float goal, float tolerance) const {
  // Свежий замер и фильтр должны подтвердить цель вместе, иначе задержка фильтра скроет перелёт.
  if (i == GRIPPER && goal == lower(i))
    return readings[i].usable() && fmaxf(measured.deg[i], readings[i].angle) <= goal + tolerance;
  if (i == GRIPPER && goal == upper(i))
    return readings[i].usable() && fminf(measured.deg[i], readings[i].angle) >= goal - tolerance;
  return fabsf(goal - measured.deg[i]) <= tolerance && fabsf(goal - readings[i].angle) <= tolerance;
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
    const float setpoint = wanted.deg[i], fresh = readings[i].angle, filtered = measured.deg[i];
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
  const float fresh = replaying && i == SHOULDER ? readings[i].angle : at;
  const float freshProgress = float(dir) * (fresh - w.angle);
  if (!dir || w.direction != dir || fminf(progress, freshProgress) >= 0.45f) {
    w = {dir, dir > 0 ? fminf(at, fresh) : fmaxf(at, fresh), now};
    return true;
  }
  const bool inUpperMargin = i && dir < 0 && w.angle >= upper(i) - positionTolerance(i) && at > upper(i);
  if (now - w.since >= MOTION_TIMEOUT_MS || (!inUpperMargin && fmaxf(progress, freshProgress) < -3.0f)) {
    Serial.print(F("WATCH J")); Serial.print(i+1);
    Serial.print(now - w.since >= MOTION_TIMEOUT_MS ? F(" stalled") : F(" wrong direction"));
    Serial.print(F(" delta_deg=")); Serial.print(at - w.angle, 1);
    Serial.print(F(" elapsed_ms=")); Serial.println(now - w.since);
    return false;
  }
  return true;
}

int8_t Drives::trimShoulder(float goal) {
  // Возобновляем коррекцию после трёх согласованных измерений. Отпускаем в нейтраль
  // раньше пересечения цели, чтобы инерция и шум потенциометра не меняли знак импульса.
  const float filtered = goal - measured.deg[SHOULDER], fresh = goal - readings[SHOULDER].angle;
  if (shoulderTrim && float(shoulderTrim) * filtered > 0.6f && float(shoulderTrim) * fresh > 0.6f)
    return shoulderTrim;
  shoulderTrim = 0;
  const float band = positionTolerance(SHOULDER);
  int8_t dir = 0;
  if (filtered > band && fresh > band) dir = 1;
  if (filtered < -band && fresh < -band) dir = -1;
  if (!dir || shoulderConfirm * dir < 0) shoulderConfirm = 0;
  shoulderConfirm += dir;
  if (shoulderConfirm * dir >= 3) { shoulderTrim = dir; shoulderConfirm = 0; }
  return shoulderTrim;
}

bool Drives::driveAxis(uint8_t i, float goal, uint32_t now, bool gentle) {
  const float at = measured.deg[i], fresh = readings[i].angle, error = goal - at;
  // Во время записанного хода вниз от верхнего положения нужен рабочий импульс.
  // При удержании, защитном возврате и движении к упору действуют мягкие коррекции.
  const bool descending = (teachDescentMask & (1 << i)) && error < 0 && !gentle && !shoulderReturn;
  const bool trimElbow = i == ELBOW && !descending && (gentle || elbowAtEndpoint ||
      (goal >= upper(i) - APPROACH_DEG && fmaxf(at, fresh) >= upper(i) - APPROACH_DEG));
  const float dead = trimElbow ? ELBOW_HOLD_DEG : positionTolerance(i);
  int8_t dir = 0;
  if (error > dead && goal - fresh > dead) dir = 1;
  if (error < -dead && goal - fresh < -dead) dir = -1;
  const bool trimShoulderHere = i == SHOULDER && (shoulderReturn ||
      (!descending && goal >= upper(i) - APPROACH_DEG && fminf(at, fresh) >= upper(i) - APPROACH_DEG));
  if (trimShoulderHere) {
    dir = trimShoulder(shoulderReturn ? upper(i) : goal);
    if (shoulderReturn && dir > 0) dir = 0;
  } else if (i == SHOULDER) {
    shoulderTrim = 0;
    shoulderConfirm = 0;
  }
  if (i == ELBOW && watch[i].direction != dir) elbowDriveFrames = 0;
  // Контроль застревания считает и промежутки между корректирующими импульсами.
  if (!motionResponding(i, dir, at, now)) return false;
  if (i == 0) {
    if (!dir) {
      if (stepIntervalUs) stopBaseSteps();
      return true;
    }
    if (!stepIntervalUs) {
      digitalWrite(ENABLE_PIN, HIGH);
      lastPulse = micros();
    }
    stepDirection = dir;
    // При отставании на 3° планировщик уже ждёт основание. Выходим на заданную
    // скорость в пределах этого окна, затем замедляемся по мере подхода к цели.
    const float stepsPerSecond = NEMA17_SPEED_DEG_S * constrain(fabsf(error) / 3.0f, 0.1f, 1.0f) * STEPS_PER_DEG;
    stepIntervalUs = static_cast<uint32_t>(1000000.0f / stepsPerSecond);
    return true;
  }
  if (trimElbow && dir) {
    // Один кадр коррекции, при отклонении более 3° — два, затем кадр нейтрали.
    const uint8_t frames = fabsf(error) > 3.0f ? 2 : 1;
    if (elbowDriveFrames >= frames) { dir = 0; elbowDriveFrames = 0; }
    else ++elbowDriveFrames;
  } else if (i == ELBOW) elbowDriveFrames = 0;
  int pulse = PWM_US[i-1][1-dir];
  if (i == SHOULDER && dir) {
    float trackingRoom = APPROACH_DEG;
    if (replaying) {
      // Минимум четверть диапазона коррекции, чтобы плечо завершало спуск под нагрузкой.
      trackingRoom = fmaxf(APPROACH_DEG * 0.25f, fminf(fabsf(error), fabsf(goal - fresh)));
    }
    pulse = shoulderPulse(dir, at, gentle || trimShoulderHere, trackingRoom);
  }
  servo[i-1].writeMicroseconds(pulse);
  return true;
}

uint8_t Drives::serviceFaultHold(uint32_t now) {
  uint8_t failedJoint = 0;
  for (uint8_t i = SHOULDER; i <= ELBOW; ++i) {
    if (!(faultHold & (1 << i))) continue;
    if (readings[i].usable() && driveAxis(i, holdPose.deg[i], now, true)) continue;
    faultHold &= ~(1 << i);
    servo[i-1].writeMicroseconds(PWM_US[i-1][1]);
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
  const Pose &setpoint = basePaused ? pausedPose : wanted;
  for (uint8_t i = basePaused ? 1 : 0; i < AXES; ++i) {
    if (!(active & (1 << i))) continue;
    if (i == GRIPPER) continue;
    if (!driveAxis(i, setpoint.deg[i], now, basePaused)) {
      badAxis = i + 1;
      return false;
    }
  }
  return true;
}
}
