/*
 * Дипломный манипулятор — Arduino Mega 2560. Откройте main.ino вместе
 * с остальными файлами этой папки. Монитор порта: 115200, «Новая строка».
 * Руководство по редактированию, таблица пинов и порядок проверки находятся рядом в README.md.
 *
 * mode joy   — goto J угол, jog J приращение, grip open / grip close.
 * mode teach — record, вести рукой, stop, play. save сохраняет в EEPROM.
 * mode fk    — при движении выводятся X/Y/Z и dX/dY/dZ, мм. Можно вести
 *              рукой со свободными приводами или использовать goto/jog.
 * mode ik    — preview/go X Y Z [0|90]; preview/go last [0|90] возвращает к позе из FK.
 *              grip off снимает сигнал с J5. Сначала установите предмет на опору.
 * start — одновременный возврат J1 к 160°, J2..J4 к 90° и закрытие захвата.
 * После 200 мс в допуске start освобождает приводы. При завершении play
 * основание J1 освобождается, а J2..J4 продолжают удерживать конечную позу.
 * При сбое связи с AS5600 во время start основание останавливается, а оси
 * с исправной обратной связью удерживают позу, пока контроллер повторяет чтение.
 * Ноль J1 берётся из zero up/flat. Его также можно задать отдельно:
 * stop, повернуть основание вдоль +X, zero base. Ноль сохраняется в EEPROM.
 * pos выводит углы; diag — исходные показания и состояние каждой оси
 * даже при ошибке другого датчика. stop освобождает все приводы.
 * J1 — основание (75..250°); J2/J3/J4/J5 — плечо, локоть, кисть и губки
 * (0..90° по датчикам). Пример: goto 2 70 задаёт плечу 70°, jog 2 -5 уменьшает задание
 * на 5°. Для новых XYZ прошивка подбирает J1–J4, четвёртое число управляет губками.
 * SERVO_SPEED_DEG_S и NEMA17_SPEED_DEG_S в Drives.h задают темп в градусах в секунду.
 * Показания J2..J5 между 90° и 100° допустимы. В diag это UPPER_MARGIN.
 * При подтверждённом превышении активное плечо мягко возвращается к 90°.
 * Начиная со 100° траектория отменяется. Плечо и предплечье удерживают свой
 * угол, если были активны и их обратная связь исправна. На отказавшем J2
 * или J3 остаётся нейтраль. diag показывает состояние D8 и D9.
 * Губки: 0° открыты, 90° закрыты. Перед stop, сменой режима или началом записи
 * установите механическую опору под руку: эти команды освобождают приводы.
 * Запись: до 220 поз с интервалом 200 мс (около 44 с). Команда save пишет
 * в область траекторий EEPROM с адреса 512; там могла остаться запись старого
 * скетча. При загрузке совместимой старой записи шкала захвата пересчитывается.
 *
 * Для привязки FK/IK в удобной согнутой позе: установить опору, ввести stop,
 * измерить наклоны плеча A, предплечья B и линии от кисти к центру захвата C
 * от горизонта в плоскости сгиба. Вперёд = 0°, вверх = +90°, вниз = -90°.
 * Ввести zero pose A B C S1 S2 S3 S4. Если знаки уже сохранены, хватит
 * zero pose A B C. Сохраняется заданный ноль основания; при первой привязке
 * текущее направление основания принимается за +X.
 * Для привязки по прямой позе: сначала stop. Установить выпрямленную руку вдоль +X
 * и послать zero flat S1 S2 S3 S4. Для прямой вертикальной позы использовать
 * zero up S1 S2 S3 S4, развернув плоскость сгиба в сторону выбранной +X.
 * Каждый S равен 1, если показание своей оси растёт при положительном
 * вращении, иначе -1. Для J1 это поворот от +X к +Y (против часовой стрелки
 * сверху), для J2..J4 — подъём относительно предыдущего звена. Сверить
 * знаки через pos. Привязка сохраняется автоматически. В верхней позе
 * TCP = (0, 0, 330) мм; раскрытие губок не изменяет TCP модели.
 */
#include <Arduino.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "Drives.h"
#include "Teaching.h"

using namespace arm;

enum Mode { JOY, TEACH, FK, IK };
Mode mode = JOY;
Drives drives;
Teaching lesson;
uint32_t replayStartedMs = 0;
Reference reference = {};
bool referenced = false, recording = false, playing = false;
uint32_t recordStart = 0, lastSample = 0, lastReport = 0;
uint32_t nextRecordMs = 0;
uint16_t playIndex = 0;
bool haveReport = false, reportedInvalid = false;
Tool lastTool = {};
// pos в FK закрепляет точку в RAM. Последующая автоматическая телеметрия её не перезаписывает.
struct FkSample { Tool tcp; Pose joints; bool available; };
bool matchesFk(const FkSample &s, const Tool &goal);
FkSample markedFk = {}, recentFk = {};

constexpr float FK_DELTA_MM = 1.0f;       // Сдвиг TCP с предыдущей строки.
constexpr uint16_t FK_REPORT_MS = 200;    // Максимум 5 строк в секунду.
Pose fromPose = {}, endPose = {};
uint8_t pathMask = 0;
// pathMask содержит оси незавершённого движения. drives.active также включает оси, удерживающие цель.
uint32_t pathElapsed = 0, pathDuration = 0;
uint32_t shoulderDuration = 0;
bool movingToStart = false;
uint8_t startStableSamples = 0;
constexpr uint8_t START_STABLE_SAMPLES = 1 + 200 / CONTROL_MS;
constexpr uint16_t BASE_RETRY_MS = 160;
// По A4 сомкнутые пустые губки могут показывать 85–90°.
constexpr float REPLAY_CLOSED_TOLERANCE_DEG = 6.0f;
bool waitingForBase = false;
uint32_t baseWaitSince = 0;
uint8_t baseGoodSamples = 0;

void cancelTrajectory() {
  pathMask = 0;
  movingToStart = false;
  waitingForBase = false;
  playing = false;
}

void releaseMotion() {
  drives.release();
  cancelTrajectory();
}

void faultMotion(uint8_t failedJoint) {
  drives.stopOnFault(failedJoint);
  cancelTrajectory();
}

bool liftingShoulder(uint8_t axis, float delta) {
  return axis == SHOULDER && (referenced && reference.direction[SHOULDER] < 0 ? delta < 0 : delta > 0);
}

bool gripEndpoint(float angle) { return angle == 0 || angle == 90; }

void plan(const Pose &end, uint8_t mask, bool independentLift) {
  // Между кадрами продолжаем записанную кривую. Измеренная поза нужна для подхода к первому кадру.
  fromPose = playing && playIndex > 0 ? lesson.pose(playIndex - 1) : drives.measured;
  endPose = end;
  pathMask = mask;
  pathElapsed = 0;
  shoulderDuration = 0;
  const bool recordedSegment = playing && playIndex > 0;
  // Отметки времени задают ритм записи. Ограничения скорости могут только удлинить сегмент.
  pathDuration = recordedSegment ? lesson.time(playIndex) - lesson.time(playIndex-1) : CONTROL_MS;
  uint8_t descendingTeachAxes = 0;
  for (uint8_t i = 0; i < AXES; ++i) {
    if (!(mask & (1 << i))) continue;
    // Повторная ручная команда продолжает предыдущую уставку, в том числе для удерживаемых осей.
    if ((independentLift || mode == IK) && (drives.active & (1 << i))) fromPose.deg[i] = drives.wanted.deg[i];
    // При ручной команде губки получают конечную цель сразу.
    if (i == GRIPPER && !recordedSegment && gripEndpoint(end.deg[i])) fromPose.deg[i] = end.deg[i];
    if (i == GRIPPER) continue; // Binary jaw events have no interpolated travel time.
    const float delta = end.deg[i] - fromPose.deg[i];
    if (playing && end.deg[i] < upper(i)) {
      // Записанная остановка может начаться раньше, чем привод завершит спуск.
      const bool finishingDescent = delta == 0 && drives.measured.deg[i] - end.deg[i] > positionTolerance(i);
      if (delta < 0 || finishingDescent) descendingTeachAxes |= 1 << i;
    }
    const uint32_t travel = axisTravelMs(i, delta);
    // В ручном режиме плечо может закончить подъём раньше остальных осей.
    // Для IK и воспроизведения все оси проходят сегмент синхронно.
    if (independentLift && liftingShoulder(i, delta)) shoulderDuration = max(uint32_t(20), travel);
    pathDuration = max(pathDuration, travel);
  }
  drives.setEndpoint(end, mask, descendingTeachAxes, playing);
  drives.target(fromPose, mask);
}

void advanceStart(uint32_t dt) {
  Pose next = drives.wanted;
  bool allAtStart = !drives.returningShoulder();
  next.deg[GRIPPER] = endPose.deg[GRIPPER];
  if (dt > 2UL * CONTROL_MS) startStableSamples = 0;
  for (uint8_t i = 0; i < GRIPPER; ++i) {
    const float step = axisSpeed(i) * float(min(dt, uint32_t(50))) * 0.001f;
    const float goal = endPose.deg[i], actual = drives.measured.deg[i];
    if (drives.atTarget(i, goal, positionTolerance(i))) {
      next.deg[i] = goal;
      continue;
    }
    allAtStart = false;
    // Отставание по обратной связи ограничивает продвижение только этой оси.
    if (fabsf(next.deg[i] - actual) > 3.0f) continue;
    const float remaining = goal - next.deg[i];
    next.deg[i] += constrain(remaining, -step, step);
  }
  drives.target(next, ALL_AXES);
  startStableSamples = allAtStart ? startStableSamples + 1 : 0;
}

void advancePath(uint32_t dt) {
  if (!pathMask) return;
  const bool followingRecording = playing && playIndex > 0;
  // Открытие и закрытие не должны останавливать интерполяцию J1–J4.
  const uint8_t followMask = pathMask & ARM_AXES;
  const bool advance = playing ? drives.canAdvancePlayback(endPose, followMask, followingRecording ? 4.0f : 3.0f)
                               : drives.near(drives.wanted, followMask, 3.0f);
  if (advance) {
    uint32_t remaining = min(dt, uint32_t(50));
    // Переносим остаток такта через границу кадра. На промежуточных кадрах
    // достаточно следования с допуском, первый и последний требуют подтверждения.
    for (;;) {
      const uint32_t step = min(remaining, pathDuration - pathElapsed);
      pathElapsed += step;
      if (!followingRecording || pathElapsed < pathDuration) break;
      // Событие губок исполняется на границе кадра, в том числе последнего.
      if (step && fromPose.deg[GRIPPER] != endPose.deg[GRIPPER]) drives.target(endPose, 1 << GRIPPER);
      if (playIndex + 1 == lesson.count) break;
      remaining -= step;
      ++playIndex;
      plan(lesson.pose(playIndex), ARM_AXES, false);
    }
    const float t = float(pathElapsed) / float(pathDuration);
    Pose p = fromPose;
    for (uint8_t i = 0; i < GRIPPER; ++i) p.deg[i] += t * (endPose.deg[i] - fromPose.deg[i]);
    if (pathElapsed == pathDuration) p.deg[GRIPPER] = endPose.deg[GRIPPER];
    if (shoulderDuration && shoulderDuration < pathDuration) {
      const float liftT = float(min(pathElapsed, shoulderDuration)) / float(shoulderDuration);
      p.deg[SHOULDER] = fromPose.deg[SHOULDER] + liftT * (endPose.deg[SHOULDER] - fromPose.deg[SHOULDER]);
    }
    // When the loaded shoulder leads a descending segment, do not drive it back
    // to an interpolation point it has already passed. Keep the recorded endpoint.
    if (followingRecording && endPose.deg[SHOULDER] < fromPose.deg[SHOULDER]) {
      p.deg[SHOULDER] = constrain(drives.measured.deg[SHOULDER], endPose.deg[SHOULDER], p.deg[SHOULDER]);
    }
    drives.target(p, pathMask);
  }
}

void finishPathIfReached() {
  if (!pathMask) return;
  if (movingToStart) {
    if (startStableSamples < START_STABLE_SAMPLES) return;
    releaseMotion();
    Serial.println(F("OK reached; drives released"));
    return;
  } else if (drives.returningShoulder() || pathElapsed < pathDuration || !drives.reached(endPose, pathMask & ARM_AXES)) {
    return;
  }
  pathMask = 0;  // Сегмент завершён. Регулятор продолжит удержание по drives.active.
  if (!playing) {
    drives.releaseBase();
    Serial.println(F("OK reached"));
    return;
  }
  if (playIndex == 0) {
    replayStartedMs = millis();
    Serial.println(F("OK first frame reached; replaying"));
  }
  if (++playIndex == lesson.count) {
    playing = false;
    drives.releaseBase();
    drives.setEndpoint(endPose, ALL_AXES);  // Вернуть обычное удержание конечной позы.
    const uint32_t actualMs = millis() - replayStartedMs;
    Serial.print(F("OK playback complete recorded_ms=")); Serial.print(lesson.time(lesson.count-1));
    Serial.print(F(" actual_ms=")); Serial.println(actualMs);
    return;
  }
  plan(lesson.pose(playIndex), ARM_AXES, false);
}

void printPose(const Pose &p, bool keepGrip) {
  for (uint8_t i = 0; i < AXES; ++i) {
    Serial.print(F(" J")); Serial.print(i + 1); Serial.print('=');
    if (i == GRIPPER && keepGrip) Serial.print(F("keep"));
    else Serial.print(p.deg[i], 1);
  }
  Serial.println();
}

void reportFK(bool force, bool mark) {
  const Tool t = forward(drives.measured, reference);
  const float dx = haveReport ? t.x - lastTool.x : 0;
  const float dy = haveReport ? t.y - lastTool.y : 0;
  const float dz = haveReport ? t.z - lastTool.z : 0;
  if (!force && haveReport && dx*dx + dy*dy + dz*dz < FK_DELTA_MM * FK_DELTA_MM) return;
  Serial.print(F("FK mm X=")); Serial.print(t.x, 1);
  Serial.print(F(" Y=")); Serial.print(t.y, 1); Serial.print(F(" Z=")); Serial.print(t.z, 1);
  Serial.print(F(" dX=")); Serial.print(dx, 1); Serial.print(F(" dY=")); Serial.print(dy, 1);
  Serial.print(F(" dZ=")); Serial.println(dz, 1);
  lastTool = t;
  haveReport = true;
  if (mode == FK) {
    recentFk = {t, drives.measured, true};
    if (mark) {
      markedFk = recentFk;
      Serial.print(F("go ")); Serial.print(t.x, 5); Serial.print(' '); Serial.print(t.y, 5);
      Serial.print(' '); Serial.print(t.z, 5);
      if (drives.atTarget(GRIPPER, 0, positionTolerance(GRIPPER))) Serial.print(F(" 0"));
      else if (drives.atTarget(GRIPPER, 90, positionTolerance(GRIPPER))) Serial.print(F(" 90"));
      Serial.println(';');
    }
  }
}

void appendTeachFrame(uint32_t elapsed, Pose pose) {
  if (drives.active & (1 << GRIPPER)) pose.deg[GRIPPER] = drives.wanted.deg[GRIPPER];
  lesson.append(uint16_t(min(elapsed, uint32_t(65535))), pose);
}

void finishRecord(uint32_t now) {
  Pose last;
  if (lesson.count < MAX_FRAMES) {
    if (drives.capturePose(last)) appendTeachFrame(now - recordStart, last);
    else {
      Serial.println(F("WARN last reading invalid; kept previous samples"));
      drives.printFeedback(drives.badAxis);
    }
  }
  recording = false;
  Serial.print(F("OK recorded frames=")); Serial.print(lesson.count);
  Serial.print(F(" duration_ms=")); Serial.println(lesson.time(lesson.count-1));
  Serial.print(F("first")); printPose(lesson.pose(0), false);
  Serial.print(F("last")); printPose(lesson.pose(lesson.count-1), false);
}

void feedbackError() {
  Serial.print(F("ERR feedback/limit "));
  drives.printFeedback(drives.badAxis);
}

bool regulateMotion(uint32_t now, bool basePaused) {
  if (drives.regulate(now, basePaused)) return true;
  const uint8_t failed = drives.badAxis;
  drives.printFeedback(failed);
  faultMotion(failed);
  Serial.print(F("ERR no commanded motion J")); Serial.println(failed);
  return false;
}

bool sensorReady() {
  if (drives.returningShoulder()) { Serial.println(F("WAIT J2 returning; stop to cancel")); return false; }
  if (drives.valid) return true;
  feedbackError();
  return false;
}

bool frameReady() {
  if (referenced) return true;
  Serial.println(F("ERR set reference: zero pose A B C S1 S2 S3 S4 or zero up|flat S1 S2 S3 S4"));
  return false;
}

bool logging = false;
uint32_t lastLogMs = 0;
constexpr uint16_t LOG_INTERVAL_MS = 100;

void logField(float value) {
#ifdef ARDUINO_ARCH_AVR
  while (Serial.availableForWrite() < 12) drives.pulse();
#endif
  Serial.print(',');
  if (isfinite(value)) Serial.print(value, 2);
}

void logSample(uint32_t now) {
  if (!logging || (mode != TEACH && mode != IK) || now - lastLogMs < LOG_INTERVAL_MS) return;
  lastLogMs = now;
  Serial.print(F("DATA,"));
  Serial.print(static_cast<unsigned long>(now));
  Serial.print(mode == TEACH ? F(",teach,") : F(",ik,"));
  if (waitingForBase) Serial.print(F("paused"));
  else if (movingToStart) Serial.print(F("start"));
  else if (recording) Serial.print(F("record"));
  else if (playing) Serial.print(playIndex ? F("play") : F("first_frame"));
  else if (pathMask) Serial.print(F("move"));
  else Serial.print(F("idle"));
  for (uint8_t i = 0; i < AXES; ++i)
    logField(drives.firstInvalid(1U << i) ? NAN : drives.measured.deg[i]);
  Tool points[AXES];
  const bool haveXYZ = referenced && !drives.firstInvalid(ARM_AXES);
  if (haveXYZ) linkPositions(drives.measured, reference, points);
  for (uint8_t i = 0; i < AXES; ++i) {
    logField(haveXYZ ? points[i].x : NAN);
    logField(haveXYZ ? points[i].y : NAN);
    logField(haveXYZ ? points[i].z : NAN);
  }
  Serial.println();
}
void tick(uint32_t now) {
  uint32_t dt = now - lastSample;
  lastSample = now;
  const bool wasReturning = drives.returningShoulder();
  const bool valid = drives.sample();
  const uint8_t lostHold = drives.serviceFaultHold(now);
  if (lostHold && drives.active) {
    recording = false;
    faultMotion(lostHold);
    if (!valid) feedbackError();
    return;
  }
  const bool teaching = recording || playing;
  const bool baseRetry = teaching ? drives.badAxis == 1 && !drives.firstInvalid((ALL_AXES & ~1))
                                  : drives.active && drives.onlyBaseBusError() && !drives.firstInvalid(ALL_AXES & ~1);
  if (!valid && baseRetry) {
    if (!waitingForBase) {
      drives.pauseBase();
      waitingForBase = true;
      baseWaitSince = now;
      startStableSamples = 0;
      haveReport = false;
      Serial.println(teaching ? F("WAIT J1 feedback; teach paused") : F("WAIT J1 I2C; motion paused"));
    }
    baseGoodSamples = 0;
  }
  if (waitingForBase && (valid || baseRetry)) {
    if (now - baseWaitSince >= BASE_RETRY_MS) {
      recording = false;
      faultMotion(1);
      reportedInvalid = !valid;
      Serial.println(teaching ? F("ERR teach interrupted; J1 feedback did not stabilize") : F("ERR motion cancelled; J1 I2C did not stabilize"));
      drives.printFeedback(1);
      return;
    }
    if (!valid || ++baseGoodSamples < 2) {
      regulateMotion(now, true);
      return;
    }
    waitingForBase = false;
    dt = 0;
    Serial.println(teaching ? F("OK J1 restored; resuming teach") : F("OK J1 I2C restored; resuming motion"));
  }
  if (!valid) {
    if (drives.active || recording || (mode == FK && !reportedInvalid)) {
      if (drives.active || recording) faultMotion(drives.badAxis);
      if (recording) {
        recording = false;
        Serial.println(F("Recording interrupted; preceding frames retained in RAM"));
      }
      feedbackError();
    }
    reportedInvalid = true;
    haveReport = false;
    return;
  }
  reportedInvalid = false;
  if (!wasReturning && drives.returningShoulder()) Serial.println(F("J2 returning below 90 deg"));
  if (recording) {
    const uint32_t elapsed = now - recordStart;
    if (elapsed >= 65535UL) finishRecord(now);
    else if (elapsed >= nextRecordMs) {
      appendTeachFrame(elapsed, drives.measured);
      // Держим исходную сетку времени. После задержки пишем только реальное измерение.
      nextRecordMs = elapsed - elapsed % SAMPLE_MS + SAMPLE_MS;
      if (lesson.count == MAX_FRAMES) finishRecord(now);
    }
  }
  if (movingToStart) advanceStart(dt);
  else if (!drives.returningShoulder()) advancePath(dt);
  if (!regulateMotion(now, false)) return;
  finishPathIfReached();
  if (mode == FK && referenced && now - lastReport >= FK_REPORT_MS) {
    lastReport = now;
    reportFK(false, false);
  }
}

// Выводим по одной строке справки или одному суставу за проход loop.
uint8_t reportLine = 0;
bool reportingHelp = false;

void serviceConsoleReport() {
  if (!reportLine) return;
  if (reportingHelp && mode == TEACH) {
    Serial.println(F("teach: record | stop | play | save | load"));
    Serial.println(F("grip open | grip close | start | pos | diag | mode joy/ik/fk | log on/off"));
    reportLine = 0;
    return;
  }
  if (!reportingHelp) {
    drives.printFeedback(reportLine);
    if (++reportLine > AXES) reportLine = 0;
    return;
  }
  switch (reportLine++) {
    case 1: Serial.println(F("mode joy|teach|fk|ik   pos   diag   stop   help   log on/off")); break;
    case 2: Serial.println(F("start: J1=160 (raw 1800), J2..J4=90, J5=90 (closed); zero base saves current J1 as yaw 0")); break;
    case 3: Serial.println(F("J1 base 75..250; J2 shoulder, J3 elbow, J4 wrist, J5 jaws 0..90 deg")); break;
    case 4: Serial.println(F("J2..J5 feedback above 90: UPPER_MARGIN; at 100: OUT_OF_RANGE. stop or mode change releases drives.")); break;
    case 5: Serial.println(F("joy/fk: goto J angle | jog J delta; all modes: grip open | grip close; diag shows D11")); break;
    case 6: Serial.println(F("teach: record | stop | play (J1 released at end) | save (EEPROM) | load")); break;
    case 7: Serial.println(F("zero flat|up S1 S2 S3 S4   (each sign: 1 or -1; drives released)")); break;
    case 8: Serial.println(F("zero pose A B C [S1 S2 S3 S4]: absolute link pitches from horizontal (deg); saved signs optional")); break;
    case 9: Serial.println(F("fk: measured XYZ and deltas in mm; pos forces a reading")); break;
    case 10: Serial.println(F("ik: preview here | preview/go last [0|90] | preview/go X Y Z [J5: 0=open, 90=closed]")); break;
    case 11: Serial.println(F("ik: grip off - disable D11 only; support the object first")); reportLine = 0; break;
  }
}

void requestReport(bool help) {
  reportingHelp = help;
  reportLine = 1;
  if (!drives.outputsEngaged() && !recording) {
    while (reportLine) serviceConsoleReport();
  }
}

bool number(const char *s, float &v) {
  char *end;
  v = static_cast<float>(strtod(s, &end));
  return end != s && *end == 0 && isfinite(v);
}

void selectMode(const char *name) {
  Mode next;
  if (!strcmp(name, "joy")) next = JOY;
  else if (!strcmp(name, "teach")) next = TEACH;
  else if (!strcmp(name, "fk")) next = FK;
  else if (!strcmp(name, "ik")) next = IK;
  else { Serial.println(F("ERR mode joy|teach|fk|ik")); return; }
  if (next != mode) {
    if (recording) finishRecord(millis());
    releaseMotion();
    mode = next;
    haveReport = false;
    reportedInvalid = false;
  }
  logging = (next == TEACH || next == IK);
  if (logging) lastLogMs = millis() - LOG_INTERVAL_MS;
  Serial.print(F("OK mode ")); Serial.println(name);
  if ((next == FK || next == IK) && !frameReady()) return;
  if (next == FK && sensorReady()) reportFK(true, false);
}

void setReference(char **v, uint8_t n) {
  const bool measured = !strcmp(v[1], "pose");
  const bool up = !strcmp(v[1], "up");
  if (measured) {
    if (n != 9 && !(n == 5 && referenced)) {
      Serial.println(F("ERR zero pose A B C S1 S2 S3 S4; first calibration needs four signs")); return;
    }
  } else if (n != 6 || (!up && strcmp(v[1], "flat") != 0)) {
    Serial.println(F("ERR see help for zero base, zero pose, zero flat or zero up")); return;
  }
  if (drives.outputsEngaged() || recording) { Serial.println(F("ERR stop first")); return; }
  if (!drives.sample()) { feedbackError(); return; }
  for (uint8_t i = 0; i < 4; ++i) {
    if (!inRange(i, drives.measured.deg[i], 2)) {
      Serial.println(F("ERR calibration pose outside working range")); return;
    }
  }
  Reference sample = reference;
  sample.upright = up;
  for (uint8_t i = 0; i < 4; ++i) {
    sample.sensor[i] = drives.measured.deg[i];
    if (n != 5) {
      float sign;
      if (!number(v[i + (measured ? 5 : 2)], sign) || fabsf(sign) != 1) {
        Serial.println(F("ERR signs +1/-1")); return;
      }
      sample.direction[i] = int8_t(sign);
    }
  }
  if (measured) {
    float pitch[3];
    for (uint8_t i = 0; i < 3; ++i) {
      if (!number(v[i + 2], pitch[i]) || fabsf(pitch[i]) > 180) {
        Serial.println(F("ERR each link pitch must be within -180..180 deg")); return;
      }
    }
    setMeasuredPitches(sample, drives.measured, pitch);
    float base;
    if (referenced) sample.sensor[0] = reference.sensor[0];
    else if (loadBaseOnly(base)) sample.sensor[0] = base;
  }
  if (!storeReference(sample)) { Serial.println(F("ERR reference write")); return; }
  reference = sample;
  referenced = true;
  markedFk.available = recentFk.available = false;
  haveReport = false;
  Serial.println(F("OK reference saved"));
  reportFK(true, false);
}

void setBaseZero() {
  if (drives.outputsEngaged() || recording) { Serial.println(F("ERR stop first")); return; }
  drives.sample();
  const float angle = drives.baseAngle();
  if (!inRange(0, angle)) {
    Serial.println(F("ERR base zero needs valid AS5600 angle in 75..250 deg"));
    drives.printFeedback(1);
    return;
  }
  if (referenced) {
    Reference next = reference;
    next.sensor[0] = angle;
    if (!storeReference(next)) { Serial.println(F("ERR reference write")); return; }
    reference = next;
    markedFk.available = recentFk.available = false;
    haveReport = false;
  } else if (!storeBaseOnly(angle)) {
    Serial.println(F("ERR base zero write")); return;
  }
  Serial.print(F("OK base zero saved; AS5600 deg=")); Serial.println(angle, 1);
}

void goToStart() {
  if (movingToStart) { Serial.println(F("BUSY start in progress")); return; }
  if (recording || playing) { Serial.println(F("ERR stop teaching/playback first")); return; }
  if (!drives.sample()) {
    if (drives.active) faultMotion(drives.badAxis);
    feedbackError();
    return;
  }
  endPose = {{BASE_START_DEG, 90, 90, 90, 90}};
  movingToStart = true;
  startStableSamples = 0;
  pathMask = ALL_AXES;
  Pose initial = drives.measured;
  for (uint8_t i = 0; i < AXES; ++i) {
    const float delta = endPose.deg[i] - initial.deg[i], dead = positionTolerance(i);
    initial.deg[i] += constrain(delta, -dead, dead);
  }
  initial.deg[GRIPPER] = endPose.deg[GRIPPER];
  drives.setEndpoint(endPose, ALL_AXES);
  drives.target(initial, ALL_AXES);
  Serial.print(F("OK start sensor targets")); printPose(endPose, false);
  if (drives.returningShoulder()) Serial.println(F("J2 returning below 90 deg"));
}

void manual(uint8_t axis, float value, bool relative) {
  if (!sensorReady()) return;
  Pose next = drives.measured;
  for (uint8_t i = 0; i < AXES; ++i)
    if (drives.active & (1 << i)) next.deg[i] = (pathMask & (1 << i)) ? endPose.deg[i] : drives.wanted.deg[i];
  if (relative) value += next.deg[axis];
  if (axis == GRIPPER && !gripEndpoint(value)) { Serial.println(F("ERR J5: 0 open or 90 closed")); return; }
  if (!inRange(axis, value)) { Serial.println(F("ERR joint limit")); return; }
  next.deg[axis] = value;
  plan(next, drives.active | (1 << axis), mode != IK);
  Serial.print(F("OK target")); printPose(next, false);
}

void commandGrip(int requested) {
  if (playing || movingToStart || (mode == TEACH && pathMask)) { Serial.println(F("BUSY motion; stop first")); return; }
  Pose pose;
  if (!drives.capturePose(pose)) { feedbackError(); return; }
  pose.deg[GRIPPER] = requested;
  const uint8_t jawMask = 1 << GRIPPER;
  if ((drives.active & jawMask) && drives.wanted.deg[GRIPPER] == requested) {
    Serial.println(F("OK target J5 already requested"));
    return;
  }
  if (mode != TEACH) {
    if (!sensorReady()) return;
    if (!pathMask) {
      endPose = fromPose = drives.measured;
      shoulderDuration = pathElapsed = 0;
      pathDuration = CONTROL_MS;
    }
    fromPose.deg[GRIPPER] = endPose.deg[GRIPPER] = requested;
    pathMask |= jawMask;
  }
  drives.target(pose, jawMask);
  if (mode == TEACH) Serial.println(requested == 0 ? F("OK J5 open") : F("OK J5 closed"));
  else Serial.println(requested == 0 ? F("OK target J5 open") : F("OK target J5 closed"));
  if (recording) {
    const uint32_t now = millis();
    appendTeachFrame(now - recordStart, pose);
    if (lesson.count == MAX_FRAMES || now - recordStart >= 65535UL) finishRecord(now);
  }
}

void teachCommand(const char *cmd) {
  if (!strcmp(cmd, "record")) {
    if (recording || playing) { Serial.println(F("ERR stop first")); return; }
    Pose first;
    if (!drives.capturePose(first)) { feedbackError(); return; }
    if (!sensorReady()) return;
    const bool holdJaw = drives.active & (1 << GRIPPER);
    if (holdJaw) first.deg[GRIPPER] = drives.wanted.deg[GRIPPER];
    releaseMotion();
    if (holdJaw) drives.target(first, 1 << GRIPPER);
    lesson.count = 0;
    lesson.append(0, first);
    recordStart = millis();
    nextRecordMs = SAMPLE_MS;
    recording = true;
    Serial.println(F("OK recording; guide arm by hand; grip open / grip close"));
  } else if (recording || playing || (drives.outputsEngaged() && (!strcmp(cmd, "save") || !strcmp(cmd, "load")))) {
    Serial.println(F("ERR stop first"));
  } else if (!strcmp(cmd, "play")) {
    if (lesson.count < 2) { Serial.println(F("ERR need at least two frames")); return; }
    if (!drives.sample()) { feedbackError(); return; }
    if (!sensorReady()) return;
    playIndex = 0;
    playing = true;
    const Pose first = lesson.pose(0);
    // Уже сомкнутый пассивный захват не дожимаем. Активное удержание не снимаем.
    if ((drives.active & (1 << GRIPPER)) || first.deg[GRIPPER] != 90 ||
        !drives.atTarget(GRIPPER, 90, REPLAY_CLOSED_TOLERANCE_DEG))
      drives.target(first, 1 << GRIPPER);
    plan(first, ARM_AXES, false);
    Serial.println(F("OK moving to first frame"));
  } else if (!strcmp(cmd, "save")) {
    Serial.println(lesson.save() ? F("OK saved EEPROM") : F("ERR save; need two frames and writable EEPROM"));
  } else if (!strcmp(cmd, "load")) {
    Serial.println(lesson.load() ? F("OK loaded EEPROM") : F("ERR no saved recording"));
  } else Serial.println(F("ERR use record, stop, play, save or load"));
}

// Распознаём числа, скопированные из отчёта (десятые) или точной команды (5 знаков).
bool sameFkNumber(float value, float saved) {
  return fabsf(value - saved) <= 0.00004f || fabsf(value - roundf(saved * 10.0f) * 0.1f) <= 0.00004f;
}

bool matchesFk(const FkSample &s, const Tool &goal) {
  return s.available && sameFkNumber(goal.x, s.tcp.x) && sameFkNumber(goal.y, s.tcp.y) &&
         sameFkNumber(goal.z, s.tcp.z);
}

void ikCommand(char **v, uint8_t n) {
  const bool move = !strcmp(v[0], "go");
  const bool last = n >= 2 && !strcmp(v[1], "last");
  const bool coordinates = !last && (n == 4 || n == 5);
  if (!(coordinates || (last && (n == 2 || n == 3)) || (!move && n == 2 && !strcmp(v[1],"here")))) {
    Serial.println(F("ERR use preview here | preview/go last [0|90] | preview/go X Y Z [J5: 0=open, 90=closed]")); return;
  }
  if (!frameReady()) return;
  if (move && !sensorReady()) return;
  const uint8_t failed = drives.firstInvalid(ARM_AXES);
  if (failed) { Serial.print(F("ERR IK feedback ")); drives.printFeedback(failed); return; }
  Tool goal = forward(drives.measured, reference);
  if (coordinates && (!number(v[1], goal.x) || !number(v[2], goal.y) || !number(v[3], goal.z))) {
    Serial.println(F("ERR coordinates")); return;
  }
  if (goal.z < 0 && !last) { Serial.println(F("ERR unreachable: check Z >= 0")); return; }
  const bool setGrip = (last && n == 3) || (coordinates && n == 5);
  float grip = 0;
  if (setGrip && (!number(v[n-1], grip) || !gripEndpoint(grip))) {
    Serial.println(F("ERR J5: 0 open or 90 closed")); return;
  }
  const FkSample *sample = nullptr;
  if (last) {
    sample = markedFk.available ? &markedFk : &recentFk;
    if (!sample->available) { Serial.println(F("ERR no FK point; mode fk then pos")); return; }
  } else if (coordinates) {
    if (matchesFk(markedFk, goal)) sample = &markedFk;
    else if (matchesFk(recentFk, goal)) sample = &recentFk;
  }
  if (sample) goal = sample->tcp;
  Pose solution;
  // Измеренная конфигурация уже задаёт проверенное FK решение; соблюдать пределы команд обязательно.
  bool measuredSolution = sample && goal.z >= 0;
  if (measuredSolution) {
    solution = sample->joints;
    for (uint8_t i=0; i<GRIPPER; ++i) measuredSolution = measuredSolution && inRange(i, solution.deg[i]);
    solution.deg[GRIPPER] = drives.measured.deg[GRIPPER];
  }
  const IkResult result = measuredSolution ? IkResult::Solved : solvePosition(goal, drives.measured, reference, solution);
  if (result != IkResult::Solved) {
    Serial.print(F("ERR unreachable: "));
    if (result == IkResult::OutsideReach) Serial.println(F("XYZ outside arm reach"));
    else if (result == IkResult::JointLimits) Serial.println(F("no XYZ solution within joint limits J1-J4"));
    else Serial.println(F("check XYZ and Z >= 0"));
    return;
  }
  constexpr uint8_t gripMask = 1 << GRIPPER;
  if (setGrip) solution.deg[GRIPPER] = grip;
  else if (drives.active & gripMask)
    solution.deg[GRIPPER] = pathMask & gripMask ? endPose.deg[GRIPPER] : drives.wanted.deg[GRIPPER];
  if (move) {
    plan(solution, setGrip ? ALL_AXES : ARM_AXES | (drives.active & gripMask), false);
    Serial.print(F("OK IK target"));
  } else Serial.print(F("OK IK preview"));
  printPose(solution, !setGrip);
  if (!move && drives.firstInvalid(1 << GRIPPER))
    Serial.println(F("WARN J5 feedback invalid; go requires valid feedback"));
}

void command(char *line) {
  constexpr uint8_t MAX_ARGS = 9;
  char *v[MAX_ARGS], *ctx;
  uint8_t n = 0;
  for (char *p = strtok_r(line, " \t", &ctx); p; p = strtok_r(nullptr, " \t", &ctx)) {
    if (n == MAX_ARGS) { Serial.println(F("ERR extra arguments")); return; }
    v[n++] = p;
  }
  if (!n) return;
  reportLine = 0;
  const char *cmd = v[0];
  if (n == 1 && !strcmp(cmd, "stop")) {
    if (recording) finishRecord(millis());
    releaseMotion();
    Serial.println(F("OK stopped"));
  } else if (n == 2 && !strcmp(cmd, "log") && (!strcmp(v[1], "on") || !strcmp(v[1], "off"))) {
    logging = !strcmp(v[1], "on");
    Serial.println(logging ? F("OK log on") : F("OK log off"));
  } else if (n == 1 && !strcmp(cmd, "help")) requestReport(true);
  else if (n == 1 && !strcmp(cmd, "start")) goToStart();
  else if (n == 1 && !strcmp(cmd, "diag")) {
    requestReport(false);
  } else if (n == 1 && !strcmp(cmd, "pos")) {
    if (sensorReady()) {
      Serial.print(F("deg")); printPose(drives.measured, false);
      drives.printRaw();
      if (referenced) reportFK(true, true);
    } else drives.printRaw();
  } else if (movingToStart && !(mode == IK && !strcmp(cmd, "preview")))
    Serial.println(F("BUSY start; wait for OK reached or use stop"));
  else if (n == 2 && !strcmp(cmd, "mode")) selectMode(v[1]);
  else if (n == 2 && !strcmp(cmd, "zero") && !strcmp(v[1], "base")) setBaseZero();
  else if (n >= 2 && !strcmp(cmd, "zero")) setReference(v, n);
  else if (mode != TEACH && n == 3 && (!strcmp(cmd, "goto") || !strcmp(cmd, "jog"))) {
    float joint, value;
    if (number(v[1], joint) && joint >= 1 && joint <= AXES && joint == floorf(joint) && number(v[2], value)) {
      if (joint == GRIPPER + 1) Serial.println(F("ERR J5: use grip open or grip close"));
      else if (mode == IK) Serial.println(F("ERR use go for IK or select mode joy"));
      else manual(uint8_t(joint) - 1, value, !strcmp(cmd, "jog"));
    }
    else Serial.println(F("ERR joint 1..5 and angle in degrees"));
  } else if (mode == IK && n == 2 && !strcmp(cmd, "grip") && !strcmp(v[1], "off")) {
    // Убираем J5 и из текущего пути, иначе следующий такт снова включит D11.
    pathMask &= ~(1U << GRIPPER);
    drives.releaseJaw();
    Serial.println(F("OK J5 D11=OFF"));
  } else if (n == 2 && !strcmp(cmd, "grip")) {
    if (!strcmp(v[1], "open")) commandGrip(0);
    else if (!strcmp(v[1], "close")) commandGrip(90);
    else Serial.println(F("ERR use grip open or grip close"));
  } else if (mode == TEACH && n == 1) teachCommand(cmd);
  else if (!strcmp(cmd, "preview") || !strcmp(cmd, "go")) {
    if (mode != IK) Serial.println(F("ERR select mode ik first"));
    else ikCommand(v, n);
  }
  else Serial.println(F("ERR command or mode; type help"));
}

void readConsole() {
  static char line[80];
  static uint8_t used = 0;
  static bool overflow = false;
  static bool invalid = false;
  static uint32_t lastByte = 0;
  static bool hinted = false;
  // Ограниченный объём ввода за цикл оставляет время генератору STEP.
  for (uint8_t n = 0; n < 24 && Serial.available(); ++n) {
    const int c = Serial.read();
    lastByte = millis();
    hinted = false;
    if (!used && !invalid && !overflow && (c == ' ' || c == '\t')) continue;
    if (c == '?' && !used && !invalid && !overflow) {
      Serial.println(F("OK serial 115200; end commands with Enter or ';'; type help"));
      return;
    }
    if (c == '\r' || c == '\n' || c == ';') {
      if (overflow) Serial.println(F("ERR line too long"));
      else if (invalid) Serial.println(F("ERR invalid character"));
      else if (used) { line[used] = 0; command(line); }
      used = 0;
      overflow = false;
      invalid = false;
      return;
    } else if (c != '\t' && (c < ' ' || c > '~')) invalid = true;
    else if (used < sizeof(line) - 1) line[used++] = static_cast<char>(tolower(c));
    else overflow = true;
  }
  if ((used || invalid || overflow) && !hinted && millis() - lastByte >= 350) {
    Serial.println(F("WAIT incomplete line; send ';' or select Newline in Serial Monitor"));
    hinted = true;
  }
}

void setup() {
  Serial.begin(115200);
  drives.begin();
  referenced = loadReference(reference);
  lesson.load();
  drives.sample();
  Serial.println(F("Mega arm ready | modes-19 | JOY | ? checks serial; type help;"));
  Serial.println(referenced ? F("Reference loaded") : F("FK/IK: set reference with zero pose, zero up or zero flat; see help"));
}

void loop() {
  // STEP обслуживается на каждом проходе, датчики и регулятор — раз в CONTROL_MS.
  // Блокирующая задержка в обработчике команды увеличит интервал между шагами J1.
  drives.pulse();
  const uint32_t now = millis();
  if (now - lastSample >= CONTROL_MS) { tick(now); logSample(now); }
  readConsole();
  serviceConsoleReport();
}
