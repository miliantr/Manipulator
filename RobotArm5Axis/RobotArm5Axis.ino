// =============================================================================
// RobotArm5Axis - closed-loop teaching-and-playback firmware
// Arduino Mega 2560, 4x continuous-rotation servo + pot feedback,
// 1x NEMA17/TB6600 base + AS5600 feedback, microSD trajectory storage,
// 4x4 keypad, EEPROM calibration, Serial diagnostics @115200.
//
// Libraries: Servo, Wire, SPI, SD, EEPROM (bundled) + Keypad (Mark Stanley,
// Alexander Brevig - install via Library Manager).
// =============================================================================
#include "RobotController.h"

RobotController robot;

void setup() {
  // Very first action: keep the TB6600 disabled (see STEPPER_COMMON_ANODE).
  digitalWrite(PIN_ENABLE, STEPPER_ENA_OFF);
  pinMode(PIN_ENABLE, OUTPUT);
  robot.begin();
}

void loop() {
  robot.updateKeypad();            // '#' (stop) is serviced first on every pass
  robot.updateConsole();
  robot.updatePositionSensors();   // 4 pots @ 500 Hz
  robot.updateEncoder();           // AS5600 @ 500 Hz, magnet status @ 20 Hz
  robot.updateSafety();            // sensor validity + controller faults -> ERROR

  robot.updateTeaching();          // record actual angles to SD
  robot.updatePlayback();          // stream SD -> interpolated targets
  robot.updateCalibration();       // servo neutral auto-search (if running)

  robot.updateServoControllers();  // 4 closed loops @ 50 Hz
  robot.updateStepperController(); // base closed loop @ 100 Hz, profile @ 1 kHz
  robot.updateDiagnostics();       // loop timing + optional monitor stream
}
