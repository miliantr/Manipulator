// =============================================================================
// AS5600Encoder - 12-bit magnetic angle sensor on the base axis (Joint 5).
// Reads RAW ANGLE over I2C, applies zero offset + direction, UNWRAPS the
// circular 0..4095 value into a continuous multi-turn joint angle (so a
// 359 deg -> 0 deg crossing is a +1 deg move, not -359 deg), filters it and
// validates I2C communication, jumps and magnet status.
// =============================================================================
#ifndef AS5600_ENCODER_H
#define AS5600_ENCODER_H

#include <Arduino.h>
#include "Types.h"

class AS5600Encoder {
public:
  static const uint8_t I2C_ADDR      = 0x36;
  static const uint8_t REG_STATUS    = 0x0B;
  static const uint8_t REG_RAW_ANGLE = 0x0C;
  static const uint8_t REG_AGC       = 0x1A;
  static const uint8_t STATUS_MH     = 0x08; // magnet too strong
  static const uint8_t STATUS_ML     = 0x10; // magnet too weak
  static const uint8_t STATUS_MD     = 0x20; // magnet detected

  enum Issue : uint8_t { ISSUE_NONE, ISSUE_I2C, ISSUE_JUMP, ISSUE_MAGNET };

  bool begin(EncoderConfig* cfg);   // true if the chip answers on I2C
  bool isConnected();

  void update();                    // angle sample; call at SENSOR_PERIOD_MS
  void updateStatus();              // magnet status; call at ENCODER_STATUS_PERIOD_MS

  int16_t readRawAngle();           // 0..4095, or -1 on I2C error
  float readDegrees();              // single turn 0..360 with zero+direction, NAN on error
  float getAngle() const { return angle_; }          // unwrapped joint angle (deg)
  float getFilteredAngle() const { return filtered_; }
  bool isValid() const { return valid_ && magnetOk_; }

  void setZeroOffset(uint16_t raw);
  uint16_t getZeroOffset() const { return cfg_->zeroOffset; }
  void setDirection(bool inverted);
  bool getDirection() const { return cfg_->inverted != 0; }
  void resync();                    // restart unwrapping from the single-turn reading

  uint16_t lastRaw() const { return lastRaw_; }
  uint8_t status() const { return status_; }
  bool magnetOk() const { return magnetOk_; }
  uint8_t agc();
  uint32_t errorCount() const { return errors_; }
  bool lastReadOk() const { return lastReadOk_; } // last I2C transfer succeeded
  Issue lastIssue() const { return (Issue)issue_; }

  static float wrap180(float deg);  // shortest signed angular difference helper

private:
  bool readRegisters(uint8_t reg, uint8_t* buf, uint8_t n);
  uint16_t relative(uint16_t raw) const;
  void markGood();
  void markBad(Issue issue);

  EncoderConfig* cfg_ = nullptr;
  bool initialised_ = false;
  bool valid_ = false;
  bool magnetOk_ = false;
  uint16_t lastRaw_ = 0;
  uint16_t lastRel_ = 0;
  int32_t accum_ = 0;      // unwrapped counts
  float angle_ = 0;
  float filtered_ = 0;
  uint8_t status_ = 0;
  uint8_t badCount_ = 0;
  uint8_t goodCount_ = 0;
  uint8_t jumpRun_ = 0;
  uint8_t issue_ = ISSUE_NONE;
  uint32_t errors_ = 0;
  bool lastReadOk_ = false;
};

const __FlashStringHelper* encIssueName(AS5600Encoder::Issue i);

#endif
