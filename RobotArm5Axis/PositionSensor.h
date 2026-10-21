// =============================================================================
// PositionSensor - potentiometer mechanically coupled to a servo joint.
// Converts ADC counts to a calibrated joint angle, filters it and validates it
// (rail detection, out-of-range, impossible jumps) with fault hysteresis.
// =============================================================================
#ifndef POSITION_SENSOR_H
#define POSITION_SENSOR_H

#include <Arduino.h>
#include "Types.h"

class PositionSensor {
public:
  enum Issue : uint8_t { ISSUE_NONE, ISSUE_RAIL, ISSUE_RANGE, ISSUE_JUMP };

  void begin(uint8_t pin, const PositionSensorConfig* cfg);
  void reset();                 // re-seed the filter (after recalibration)
  void update();                // one ADC sample; call at SENSOR_PERIOD_MS

  int16_t raw() const { return lastRaw_; }
  float filteredRaw() const { return filtRaw_; }
  float angle() const { return angle_; }          // filtered, calibrated (deg)
  float rawToAngle(float raw) const;
  bool isValid() const { return valid_; }
  Issue lastIssue() const { return (Issue)issue_; }
  // Direct averaged read for calibration (blocking); optional spacing between
  // samples and the lowest/highest reading (noise).
  uint16_t averageRaw(uint8_t samples, uint16_t spacingUs = 0,
                      int16_t* lo = nullptr, int16_t* hi = nullptr) const;

  // Diagnostics since the last clearStats(): raw extremes and rejected readings.
  int16_t seenMin() const { return seenMin_; }
  int16_t seenMax() const { return seenMax_; }
  uint16_t railCount() const { return railCount_; }
  uint16_t rangeCount() const { return rangeCount_; }
  uint16_t jumpCount() const { return jumpCount_; }
  uint32_t sampleCount() const { return samples_; }
  void clearStats();

private:
  uint8_t pin_ = 0;
  const PositionSensorConfig* cfg_ = nullptr;
  int16_t lastRaw_ = 0;
  float filtRaw_ = 0;
  float angle_ = 0;
  bool initialised_ = false;
  bool valid_ = false;
  uint8_t badCount_ = 0;
  uint8_t goodCount_ = 0;
  uint8_t jumpRun_ = 0;
  uint8_t issue_ = ISSUE_NONE;
  int16_t seenMin_ = 1023, seenMax_ = 0;
  uint16_t railCount_ = 0, rangeCount_ = 0, jumpCount_ = 0;
  uint32_t samples_ = 0;
};

const __FlashStringHelper* potIssueName(PositionSensor::Issue i);

#endif
