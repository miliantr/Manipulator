// =============================================================================
// CalibrationStore - persistent calibration in EEPROM.
// Layout: one CalibrationData record at address 0, protected by magic, version,
// size and CRC16. Written only on explicit "cal save" (EEPROM.put only rewrites
// bytes that changed), never during normal operation -> negligible wear.
// A record of the previous format (version 2) is migrated automatically.
// =============================================================================
#ifndef CALIBRATION_STORE_H
#define CALIBRATION_STORE_H

#include <Arduino.h>
#include "Types.h"

// Previous record format (firmware 1.x, version 2) - read once for migration.
namespace CalV2 {
struct ServoConfig {
  uint16_t stopPWM, minPWM, maxPWM;
  uint8_t inverted;
  float minAngle, maxAngle, deadband, kp;
  uint16_t minEffort;
  float maxSpeed, ffGain;
};
struct StepperConfig {
  uint16_t stepsPerRev;
  uint8_t microstepping, invertDir;
  float gearRatio, minAngle, maxAngle, maxSpeed, accel, deadband, kp;
};
struct CalibrationData {
  uint32_t magic;
  uint16_t version, size, flags, samplePeriodMs;
  PositionSensorConfig pot[NUM_SERVO_JOINTS];
  ServoConfig servo[NUM_SERVO_JOINTS];
  EncoderConfig enc;
  StepperConfig stepper;
  uint16_t crc;
};
}

class CalibrationStore {
public:
  enum LoadResult : uint8_t { LOAD_DEFAULTS, LOAD_OK, LOAD_MIGRATED };

  CalibrationData data;

  LoadResult load();    // LOAD_MIGRATED: v2 record converted (and saved)
  void save();
  void setDefaults();
  bool isComplete() const { return (data.flags & CAL_ALL) == CAL_ALL; }

  static uint16_t crc16(const uint8_t* p, size_t n);
};

#endif
