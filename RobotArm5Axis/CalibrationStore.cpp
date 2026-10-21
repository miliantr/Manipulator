#include "CalibrationStore.h"
#include <EEPROM.h>
#include <stddef.h>

static const uint32_t CAL_MAGIC   = 0x35424F52UL; // "ROB5"
static const uint16_t CAL_VERSION = 3;            // v3: effortUp/effortDown, brakeS, measured steps/deg
static const int      CAL_ADDR    = EEPROM_CAL_ADDR;
static_assert(EEPROM_CAL_ADDR + sizeof(CalibrationData) <= (size_t)EEPROM_SETTINGS_ADDR,
              "calibration record overlaps the EEPROM settings area");

uint16_t CalibrationStore::crc16(const uint8_t* p, size_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)(*p++) << 8;
    for (uint8_t i = 0; i < 8; ++i) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

// Defaults are deliberately conservative placeholders. Every CAL_* flag is
// cleared, so closed-loop playback is refused until the robot is calibrated.
void CalibrationStore::setDefaults() {
  memset(&data, 0, sizeof(data));
  data.magic          = CAL_MAGIC;
  data.version        = CAL_VERSION;
  data.size           = sizeof(CalibrationData);
  data.flags          = 0;
  data.samplePeriodMs = DEFAULT_SAMPLE_PERIOD_MS;

  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) {
    PositionSensorConfig& p = data.pot[i];
    p.rawMin   = 20;       // [HW] placeholder - calibrate with "cal pot". Kept off the
    p.rawMax   = 1003;     // rails so an uncalibrated pot at 0/1023 is still reported
    p.angleMin = 0.0f;     // [HW] typical 270 deg electrical pot travel - calibrate
    p.angleMax = 270.0f;
    p.offset   = 0.0f;
    p.inverted = 0;

    ServoConfig& s = data.servo[i];
    s.stopPWM    = 1472;   // [HW] = Servo::write(90); "cal servo n" finds the real still pulse
    s.minPWM     = 1172;   // +-300 us output range
    s.maxPWM     = 1772;
    s.inverted   = 0;
    s.minAngle   = 10.0f;  // placeholder limits - set with "limit"
    s.maxAngle   = 260.0f;
    s.deadband   = 1.5f;   // [TUNE]
    s.kp         = 4.0f;   // [TUNE] us/deg
    s.effortUp   = 15;     // measured by "cal servo n"; the controller adds more when stuck
    s.effortDown = 15;
    s.maxSpeed   = 30.0f;  // [TUNE] deg/s
    s.ffGain     = 0.0f;   // measured by "cal servo n"
    s.brakeS     = 0.15f;  // [TUNE] coast-in lookahead
  }

  data.enc.zeroOffset = 0;
  data.enc.inverted   = 0;

  StepperConfig& st = data.stepper;
  st.stepsPerRev   = 200;   // [HW] informative; "cal step auto" measures steps/deg directly
  st.microstepping = 16;
  st.invertDir     = 0;
  st.gearRatio     = 1.0f;
  st.minAngle      = -90.0f;
  st.maxAngle      = 90.0f;
  st.maxSpeed      = 30.0f; // [TUNE] deg/s
  st.accel         = 60.0f; // [TUNE] deg/s^2
  st.deadband      = 0.5f;  // [TUNE] deg
  st.kp            = 4.0f;  // [TUNE] 1/s
  st.stepsPerDegMeasured = 0.0f;
}

CalibrationStore::LoadResult CalibrationStore::load() {
  {
    CalibrationData tmp;
    EEPROM.get(CAL_ADDR, tmp);
    if (tmp.magic == CAL_MAGIC && tmp.version == CAL_VERSION && tmp.size == sizeof(CalibrationData) &&
        tmp.crc == crc16(reinterpret_cast<const uint8_t*>(&tmp), offsetof(CalibrationData, crc))) {
      data = tmp;
      return LOAD_OK;
    }
  }
  // Previous format: keep everything the user already calibrated.
  CalV2::CalibrationData old;
  EEPROM.get(CAL_ADDR, old);
  setDefaults();
  if (old.magic != CAL_MAGIC || old.version != 2 || old.size != sizeof(CalV2::CalibrationData) ||
      old.crc != crc16(reinterpret_cast<const uint8_t*>(&old), offsetof(CalV2::CalibrationData, crc)))
    return LOAD_DEFAULTS;

  data.flags = old.flags & (uint16_t)~CAL_STEPPER;   // steps/deg is now measured: redo "cal step auto"
  data.samplePeriodMs = old.samplePeriodMs;
  for (uint8_t i = 0; i < NUM_SERVO_JOINTS; ++i) {
    data.pot[i] = old.pot[i];
    const CalV2::ServoConfig& o = old.servo[i];
    ServoConfig& s = data.servo[i];
    s.minAngle = o.minAngle;
    s.maxAngle = o.maxAngle;
    s.deadband = o.deadband;
    s.kp = o.kp;
    s.maxSpeed = o.maxSpeed;
    if (old.flags & CAL_SERVO(i)) {        // calibrated servo: keep its measured values
      s.stopPWM = o.stopPWM;
      s.inverted = o.inverted;
      s.effortUp = s.effortDown = o.minEffort;
      s.ffGain = o.ffGain;
      s.minPWM = (uint16_t)max((int)SERVO_PWM_ABS_MIN, (int)o.stopPWM - 300);
      s.maxPWM = (uint16_t)min((int)SERVO_PWM_ABS_MAX, (int)o.stopPWM + 300);
    }                                      // otherwise: new defaults (stop = write(90))
  }
  data.enc = old.enc;
  StepperConfig& st = data.stepper;
  st.stepsPerRev = old.stepper.stepsPerRev;
  st.microstepping = old.stepper.microstepping;
  st.invertDir = old.stepper.invertDir;
  st.gearRatio = old.stepper.gearRatio;
  st.minAngle = old.stepper.minAngle;
  st.maxAngle = old.stepper.maxAngle;
  st.maxSpeed = old.stepper.maxSpeed;
  st.accel = old.stepper.accel;
  st.deadband = old.stepper.deadband;
  st.kp = old.stepper.kp;
  save();
  return LOAD_MIGRATED;
}

void CalibrationStore::save() {
  data.magic   = CAL_MAGIC;
  data.version = CAL_VERSION;
  data.size    = sizeof(CalibrationData);
  data.crc     = crc16(reinterpret_cast<const uint8_t*>(&data), offsetof(CalibrationData, crc));
  EEPROM.put(CAL_ADDR, data); // update semantics: unchanged bytes are not rewritten
}
