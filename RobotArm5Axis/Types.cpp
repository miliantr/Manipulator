#include "Types.h"

const __FlashStringHelper* faultName(FaultCode c) {
  switch (c) {
    case FAULT_NONE:           return F("none");
    case FAULT_SENSOR_POT:     return F("potentiometer sensor invalid");
    case FAULT_SENSOR_ENCODER: return F("AS5600 encoder invalid");
    case FAULT_STALL:          return F("axis stalled (no motion while driven)");
    case FAULT_FOLLOWING:      return F("following error too large");
    case FAULT_LIMIT:          return F("joint limit violated");
    case FAULT_STEP_MISMATCH:  return F("stepper/encoder mismatch (missed steps or slip)");
    case FAULT_SD_WRITE:       return F("SD write failure");
    case FAULT_SD_READ:        return F("SD read failure");
    case FAULT_TRAJ_CORRUPT:   return F("trajectory file corrupted");
    case FAULT_START_TIMEOUT:  return F("could not reach trajectory start");
    case FAULT_EEPROM_WRITE:   return F("EEPROM trajectory write failure");
  }
  return F("unknown");
}

const __FlashStringHelper* stateName(SystemState s) {
  switch (s) {
    case SystemState::IDLE:     return F("IDLE");
    case SystemState::TEACHING: return F("TEACHING");
    case SystemState::PLAYBACK: return F("PLAYBACK");
    case SystemState::ERROR:    return F("ERROR");
  }
  return F("?");
}
