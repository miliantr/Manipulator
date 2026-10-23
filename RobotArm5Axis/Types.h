// =============================================================================
// Types.h - shared enums and calibration structures.
// All structures are packed by the AVR ABI (1-byte alignment), so they can be
// stored in EEPROM as-is.
// =============================================================================
#ifndef TYPES_H
#define TYPES_H

#include <Arduino.h>
#include "Config.h"

// Scoped enum on purpose: the Keypad library declares an unscoped enumerator
// named IDLE (KeyState), which would collide with a plain "enum { IDLE }".
enum class SystemState : uint8_t { IDLE, TEACHING, PLAYBACK, ERROR };

enum FaultCode : uint8_t {
  FAULT_NONE = 0,
  FAULT_SENSOR_POT,       // potentiometer invalid while it was needed
  FAULT_SENSOR_ENCODER,   // AS5600 I2C / magnet failure while it was needed
  FAULT_STALL,            // axis commanded but did not move
  FAULT_FOLLOWING,        // tracking error too large for too long
  FAULT_LIMIT,            // joint left its allowed range
  FAULT_STEP_MISMATCH,    // stepper step count disagrees with AS5600 (missed steps / slip)
  FAULT_SD_WRITE,         // recording could not be written
  FAULT_SD_READ,          // playback file could not be read
  FAULT_TRAJ_CORRUPT,     // malformed / inconsistent trajectory
  FAULT_START_TIMEOUT,    // robot could not reach the first trajectory sample
  FAULT_EEPROM_WRITE      // EEPROM trajectory could not be written / verified
};

const __FlashStringHelper* faultName(FaultCode c);
const __FlashStringHelper* stateName(SystemState s);

// Potentiometer -> joint angle mapping (one per pot, independent).
//   n     = (raw - rawMin) / (rawMax - rawMin)      (inverted: n = 1 - n)
//   angle = angleMin + n * (angleMax - angleMin) + offset
struct PositionSensorConfig {
  int16_t rawMin;
  int16_t rawMax;
  float   angleMin;
  float   angleMax;
  float   offset;
  uint8_t inverted;
};

// Continuous-rotation servo closed-loop parameters (one per servo).
// PWM values are pulse widths in microseconds (Servo::writeMicroseconds);
// Servo::write(90) = 1472 us.
struct ServoConfig {
  uint16_t stopPWM;    // [HW] still pulse (no rotation)
  uint16_t minPWM;     // lowest pulse allowed
  uint16_t maxPWM;     // highest pulse allowed
  uint8_t  inverted;   // 1: PWM above stop DEcreases the joint angle
  float    minAngle;   // joint limits (deg)
  float    maxAngle;
  float    deadband;   // deg
  float    kp;         // us per deg of error
  uint16_t effortUp;   // us beyond stop needed to start moving towards +angle (breakaway)
  uint16_t effortDown; // ... towards -angle (differs when the joint carries weight)
  float    maxSpeed;   // deg/s setpoint slew limit
  float    ffGain;     // us per deg/s: velocity feed-forward (0 = off)
  float    brakeS;     // stop driving when |error| < speed * brakeS (heavy, coasting joints)
};

struct EncoderConfig {
  uint16_t zeroOffset; // raw 12-bit reading that corresponds to joint 0 deg
  uint8_t  inverted;   // 1: reverse counting direction
};

struct StepperConfig {
  uint16_t stepsPerRev;   // [HW] full steps per motor revolution (1.8 deg -> 200)
  uint8_t  microstepping; // [HW] TB6600 DIP switches SW1..SW3 (informative: "cal step auto" measures steps/deg)
  uint8_t  invertDir;     // 1: swap DIR polarity so +steps = +joint angle
  float    gearRatio;     // [HW] motor revolutions per joint revolution
  float    minAngle;      // joint limits (deg), must lie inside (-180, 180)
  float    maxAngle;
  float    maxSpeed;      // deg/s (joint)
  float    accel;         // deg/s^2 (joint)
  float    deadband;      // deg
  float    kp;            // 1/s : (deg/s) of correction per deg of error
  float    stepsPerDegMeasured; // set by "cal step auto"; 0 = use stepsPerRev*micro*gear
};

struct CalibrationData {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint16_t flags;          // CAL_* completeness bits
  uint16_t samplePeriodMs;
  PositionSensorConfig pot[NUM_SERVO_JOINTS];
  ServoConfig          servo[NUM_SERVO_JOINTS];
  EncoderConfig        enc;
  StepperConfig        stepper;
  uint16_t crc;            // CRC16-CCITT over all preceding bytes
};

#endif // TYPES_H
