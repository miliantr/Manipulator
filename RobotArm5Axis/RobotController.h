// =============================================================================
// RobotController - owns every subsystem (static allocation, no heap objects)
// and runs the system state machine IDLE / TEACHING / PLAYBACK / ERROR.
// loop() calls the update*() methods in a fixed order; each one returns
// quickly, so keypad, sensors, SD streaming, servo loops and the stepper loop
// run cooperatively. Step pulses themselves come from a timer interrupt.
// =============================================================================
#ifndef ROBOT_CONTROLLER_H
#define ROBOT_CONTROLLER_H

#include <Arduino.h>
#include "Config.h"
#include "Types.h"
#include "CalibrationStore.h"
#include "PositionSensor.h"
#include "AS5600Encoder.h"
#include "ServoController.h"
#include "ServoCalibrator.h"
#include "StepperController.h"
#include "BaseAxisController.h"
#include "SDManager.h"
#include "KeypadController.h"
#include "TrajectoryRecorder.h"
#include "TrajectoryPlayer.h"
#include "CsvFileSource.h"
#include "EepromTrajectory.h"
#include "SerialConsole.h"

// Where teaching records to and playback reads from (keypad B / "media").
enum class Medium : uint8_t { SD_CARD = 0, EEPROM_INTERNAL = 1 };

class RobotController {
public:
  RobotController();
  void begin();

  // ---- main loop stages -----------------------------------------------------
  void updateKeypad();
  void updateConsole();
  void updatePositionSensors();
  void updateEncoder();
  void updateSafety();
  void updateTeaching();
  void updatePlayback();
  void updateCalibration();
  void updateServoControllers();
  void updateStepperController();
  void updateDiagnostics();

  // ---- operator commands ----------------------------------------------------
  void handleKey(char key);
  bool startTeaching();
  bool stopTeaching();
  bool startPlayback();
  void stopPlayback();
  void cancel();
  void emergencyStop();
  bool resetError();
  void releaseAll();
  void printStatus();
  void applyCalibration();
  bool selectMedium(Medium m);   // IDLE only; stored in EEPROM
  void printMedium();
  Medium medium() const { return medium_; }

  // ---- queries ----------------------------------------------------------------
  SystemState state() const { return state_; }
  float jointAngle(uint8_t j) const;
  bool jointValid(uint8_t j) const;
  float jointMin(uint8_t j) const;
  float jointMax(uint8_t j) const;
  bool axisActive(uint8_t j) const;
  bool anyAxisActive() const;
  bool calibrating() const { return servoCal_.isRunning(); }

private:
  friend class SerialConsole;

  void enterError(FaultCode code, uint8_t joint);
  void stopAllActuators();
  bool checkSensors(bool report);
  bool checkCalibration(bool report);
  bool enableAllAxes();
  bool allAxesAtTarget() const;
  void finishPlayback(const __FlashStringHelper* msg);
  void printJoint(uint8_t j);
  void loadMedium();
  bool startTeachingEeprom();
  bool stopTeachingEeprom();
  void abortRecordings();

  CalibrationStore cal_;
  PositionSensor pots_[NUM_SERVO_JOINTS];
  AS5600Encoder enc_;
  ServoController servos_[NUM_SERVO_JOINTS];
  ServoCalibrator servoCal_;
  StepperController stepper_;
  BaseAxisController base_;
  SDManager sd_;
  KeypadController keypad_;
  TrajectoryRecorder recorder_;
  EepromTrajectory eepTraj_;
  CsvFileSource csvSource_;
  TrajectoryPlayer player_;
  SerialConsole console_;
  Medium medium_ = Medium::SD_CARD;

  SystemState state_ = SystemState::IDLE;
  FaultCode fault_ = FAULT_NONE;
  uint8_t faultJoint_ = 255;
  bool encoderPresent_ = false;
  bool sensorWarned_[NUM_JOINTS] = {false, false, false, false, false};
  TrajectoryPlayer::Phase lastPhase_ = TrajectoryPlayer::PH_IDLE;

  uint32_t lastSensorMs_ = 0;
  uint32_t lastEncMs_ = 0;
  uint32_t lastEncStatusMs_ = 0;
  uint32_t lastMonitorMs_ = 0;
  uint16_t monitorPeriodMs_ = 0;   // 0 = off
  bool monitorRaw_ = false;        // "mon raw": raw pot counts instead of angles
  uint32_t loopCount_ = 0;
  uint32_t loopWindowStartMs_ = 0;
  uint16_t loopMaxUs_ = 0;
  uint32_t lastLoopUs_ = 0;
  uint16_t loopRateHz_ = 0;
};

#endif
