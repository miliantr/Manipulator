#pragma once

#include "Kinematics.h"
#include "MotionParameters.h"
#include <Servo.h>

class __FlashStringHelper;

namespace arm {
constexpr float BASE_START_DEG = 160.0f;
static_assert(BASE_MIN_DEG < BASE_START_DEG && BASE_START_DEG < BASE_MAX_DEG, "J1 home outside cable limits");
constexpr int BASE_START_RAW = 1800;
constexpr uint16_t MOTION_TIMEOUT_MS = 1800;
// Два направления J5. Меняем ширину импульса сразу при смене команды.
constexpr int16_t JAW_OPEN_US = 500, JAW_CLOSED_US = 2500;
constexpr uint8_t SHOULDER = 1;  // J2 в массивах с индексами 0..4.

class Drives {
public:
  void begin();
  bool sample();
  Pose latestPose() const;
  bool capturePose(Pose &out);  // Свежий кадр для record/stop, без задержки межкадрового фильтра.
  bool returningShoulder() const { return shoulderReturn; }
  bool checkingBase() const;
  bool onlyBaseBusError() const { return badAxis == 1 && readings[0].state == BUS_ERROR; }
  float baseAngle() const { return readings[0].angle; }
  uint8_t firstInvalid(uint8_t mask) const;
  void printRaw() const;
  void printFeedback(uint8_t joint); // Строка последнего измерения J1..J5.
  void release();
  void stopOnFault(uint8_t failedJoint);
  uint8_t serviceFaultHold(uint32_t now);
  bool outputsEngaged();
  void pauseBase();
  void holdEndpoint();
  void setEndpoint(const Pose &end, uint8_t mask, uint8_t descendingAxes = 0, bool playback = false);
  void target(const Pose &next, uint8_t mask);
  void releaseJaw();
  void pulse();                     // Частый вызов из loop для TB6600.
  bool regulate(uint32_t now, bool basePaused = false);
  bool near(const Pose &other, uint8_t mask, float tolerance) const;
  bool canAdvancePlayback(const Pose &end, uint8_t mask, float tolerance) const;
  bool reached(const Pose &goal, uint8_t mask) const;
  bool atTarget(uint8_t axis, float goal, float tolerance) const;
  Pose measured = {}, wanted = {}; // Измеренная поза и промежуточное задание текущего цикла.
  bool valid = false;
  uint8_t active = 0, badAxis = 0;
private:
  enum SampleState : uint8_t { GOOD, BUS_ERROR, MAGNET_ERROR, ADC_RAIL, ANGLE_LIMIT, UPPER_MARGIN, LOWER_MARGIN, ANGLE_JUMP };
  struct Reading {
    float raw, angle;
    SampleState state;
    bool usable() const { return state == GOOD || state == UPPER_MARGIN || state == LOWER_MARGIN; }
  };
  Reading readings[AXES] = {};
  Reading readBase();
  Reading readAxis(uint8_t axis);
  struct History { float a, b, c; uint32_t since; bool ready; };
  History history[AXES-1] = {};
  float filterAngle(uint8_t axis, float angle, uint32_t now);
  void stopOutputs(bool keepLoadAxes);
  void stopBaseSteps();
  bool motionResponding(uint8_t axis, int8_t dir, float angle, uint32_t now);
  bool motionFault(uint8_t axis, float angle, uint32_t now, const __FlashStringHelper *reason);
  bool driveBase(float goal, uint32_t now);
  bool driveServo(uint8_t axis, float goal, uint32_t now, bool gentle);
  void commandJaw(float goal);
  int trackingPulse(uint8_t axis, int8_t dir, float error, uint32_t now);
  uint8_t faultHold = 0;
  Pose holdPose = {}, pausedPose = {};
  uint16_t busErrors = 0, baseReadsRecovered = 0, baseSpikes = 0;
  uint8_t baseTx = 0, baseRx = 0;
  bool baseTimeout = false;
  Servo servo[4];
  uint8_t descentMask = 0;
  bool replaying = false;
  Pose endpoint = {};
  bool elbowAtEndpoint = false;
  uint8_t elbowDriveFrames = 0;
  struct Watch { int8_t direction; float angle; uint32_t since; bool boost; };
  Watch watch[GRIPPER] = {};  // Только J1–J4 работают с контролем перемещения.
  bool shoulderReturn = false;
  int8_t shoulderTrim = 0;
  int shoulderConfirm = 0;
  int8_t trimShoulder(float goal, uint32_t now);
  uint32_t returnSince = 0;
  uint32_t stepIntervalUs = 0;
  enum BasePhase : uint8_t { RAMP, TRACK, CHECK };
  BasePhase basePhase = RAMP;
  uint32_t baseCheckSince = 0;
  uint16_t baseChecksRecovered = 0, stepsSinceProgress = 0;
  int8_t checkSamples = 0;
  float checkAngle = 0;
  float baseSpeed = 0;
  int8_t stepDirection = 0;
  uint32_t lastPulse = 0;
};
}
