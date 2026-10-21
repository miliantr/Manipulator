// =============================================================================
// SerialConsole - line-based diagnostic/calibration command interface
// (115200 baud, commands terminated by newline). Non-blocking: characters are
// collected into a fixed 64-byte buffer; overlong lines are rejected.
// =============================================================================
#ifndef SERIAL_CONSOLE_H
#define SERIAL_CONSOLE_H

#include <Arduino.h>
#include "Config.h"

class RobotController;

class SerialConsole {
public:
  explicit SerialConsole(RobotController& robot) : robot_(robot) {}
  void update();
  void printHelp();

private:
  void execute(char* line);
  bool requireQuiet();
  bool parseJoint(const char* s, uint8_t count, uint8_t& idx);

  void cmdPot(char** t, uint8_t n);
  void cmdEncoder();
  void cmdServo(char** t, uint8_t n);
  void cmdGoto(char** t, uint8_t n);
  void cmdHold();
  void cmdStepper(char** t, uint8_t n);
  void cmdMonitor(char** t, uint8_t n);
  void cmdPeriod(char** t, uint8_t n);
  void cmdLimit(char** t, uint8_t n);
  void cmdSd();
  void cmdCal(char** t, uint8_t n);
  void calPot(char** t, uint8_t n);
  void calServo(char** t, uint8_t n);
  void calEncoder(char** t, uint8_t n);
  void calStepper(char** t, uint8_t n);
  void printCalibration();

  RobotController& robot_;
  char buf_[SERIAL_LINE_MAX];
  uint8_t len_ = 0;
  bool overflow_ = false;

  // two-point pot calibration scratch (RAM only)
  uint16_t potCalRaw_[NUM_SERVO_JOINTS][2];
  uint8_t potCalNoise_[NUM_SERVO_JOINTS][2];   // half the min..max spread (counts)
  float potCalAngle_[NUM_SERVO_JOINTS][2];
  uint8_t potCalHave_[NUM_SERVO_JOINTS] = {0, 0, 0, 0};
  bool stepSprSet_ = false;
  bool stepMicroSet_ = false;
};

#endif
