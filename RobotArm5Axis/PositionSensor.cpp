#include "PositionSensor.h"

const __FlashStringHelper* potIssueName(PositionSensor::Issue i) {
  switch (i) {
    case PositionSensor::ISSUE_NONE:  return F("none");
    case PositionSensor::ISSUE_RAIL:  return F("stuck at 0/1023 (pot at the end of its track, or GND/5V/wiper wiring)");
    case PositionSensor::ISSUE_RANGE: return F("outside calibrated range");
    case PositionSensor::ISSUE_JUMP:  return F("impossible jump (noise/contact)");
  }
  return F("?");
}

void PositionSensor::begin(uint8_t pin, const PositionSensorConfig* cfg) {
  pin_ = pin;
  cfg_ = cfg;
  pinMode(pin_, INPUT);
  valid_ = false;          // becomes valid after SENSOR_RECOVER_COUNT good samples
  reset();
}

// Re-seed the filter after a calibration change. Validity is not cleared here:
// the bad-sample counter re-evaluates it against the new calibration within
// SENSOR_FAULT_COUNT samples.
void PositionSensor::reset() {
  initialised_ = false;
  badCount_ = 0;
  goodCount_ = 0;
  jumpRun_ = 0;
  issue_ = ISSUE_NONE;
}

void PositionSensor::clearStats() {
  seenMin_ = 1023; seenMax_ = 0;
  railCount_ = rangeCount_ = jumpCount_ = 0;
  samples_ = 0;
}

float PositionSensor::rawToAngle(float raw) const {
  float span = (float)(cfg_->rawMax - cfg_->rawMin);
  if (span < 1.0f) span = 1.0f;
  float n = (raw - (float)cfg_->rawMin) / span;
  if (cfg_->inverted) n = 1.0f - n;
  return cfg_->angleMin + n * (cfg_->angleMax - cfg_->angleMin) + cfg_->offset;
}

uint16_t PositionSensor::averageRaw(uint8_t samples, uint16_t spacingUs, int16_t* lo, int16_t* hi) const {
  if (samples == 0) samples = 1;
  uint32_t sum = 0;
  int16_t mn = 1023, mx = 0;
  for (uint8_t i = 0; i < samples; ++i) {
    const int16_t r = analogRead(pin_);
    sum += (uint16_t)r;
    if (r < mn) mn = r;
    if (r > mx) mx = r;
    if (spacingUs) delayMicroseconds(spacingUs);
  }
  if (lo) *lo = mn;
  if (hi) *hi = mx;
  return (uint16_t)((sum + samples / 2) / samples);
}

void PositionSensor::update() {
  const int16_t r = analogRead(pin_);
  lastRaw_ = r;
  if (r < seenMin_) seenMin_ = r;
  if (r > seenMax_) seenMax_ = r;
  samples_++;

  const int16_t lo = min(cfg_->rawMin, cfg_->rawMax) - POT_RANGE_MARGIN;
  const int16_t hi = max(cfg_->rawMin, cfg_->rawMax) + POT_RANGE_MARGIN;

  // A calibration point at a rail means that end of the joint range really uses
  // the pot up to the end of its track: 0/1023 is then a position, not a fault.
  const bool lowRailOk  = min(cfg_->rawMin, cfg_->rawMax) <= POT_RAIL_LOW + POT_RAIL_CAL_TOL;
  const bool highRailOk = max(cfg_->rawMin, cfg_->rawMax) >= POT_RAIL_HIGH - POT_RAIL_CAL_TOL;

  uint8_t issue = ISSUE_NONE;
  if ((r <= POT_RAIL_LOW && !lowRailOk) || (r >= POT_RAIL_HIGH && !highRailOk)) {
    issue = ISSUE_RAIL;
  } else if (r < lo || r > hi) {
    issue = ISSUE_RANGE;
  } else if (initialised_ && fabs((float)r - filtRaw_) > (float)POT_MAX_JUMP) {
    issue = ISSUE_JUMP;
    // A persistent step is real (e.g. contact restored): re-seed the filter.
    if (++jumpRun_ >= POT_JUMP_RESYNC) { filtRaw_ = r; jumpRun_ = 0; }
  }

  if (issue == ISSUE_NONE) {
    jumpRun_ = 0;
    if (!initialised_) { filtRaw_ = r; initialised_ = true; }
    else filtRaw_ += POT_FILTER_ALPHA * ((float)r - filtRaw_);
    angle_ = rawToAngle(filtRaw_);
    if (badCount_ > 0) badCount_--;
    if (goodCount_ < 255) goodCount_++;
    if (!valid_ && badCount_ == 0 && goodCount_ >= SENSOR_RECOVER_COUNT) valid_ = true;
  } else {
    issue_ = issue;
    if (issue == ISSUE_RAIL) { if (railCount_ < 65535) railCount_++; }
    else if (issue == ISSUE_RANGE) { if (rangeCount_ < 65535) rangeCount_++; }
    else if (jumpCount_ < 65535) jumpCount_++;
    // A rejected noise spike does not touch the filter, so it only counts in the
    // leaky counter. A wiring fault (rail) or out-of-range reading restarts the
    // recovery: those must be gone for SENSOR_RECOVER_COUNT samples in a row.
    if (issue != ISSUE_JUMP) goodCount_ = 0;
    if (badCount_ < 255) badCount_++;
    if (badCount_ >= SENSOR_FAULT_COUNT) valid_ = false;
  }
}
