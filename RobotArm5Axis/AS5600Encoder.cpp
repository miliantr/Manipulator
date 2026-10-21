#include "AS5600Encoder.h"
#include <Wire.h>

static const float COUNTS_TO_DEG = 360.0f / 4096.0f;

const __FlashStringHelper* encIssueName(AS5600Encoder::Issue i) {
  switch (i) {
    case AS5600Encoder::ISSUE_NONE:   return F("none");
    case AS5600Encoder::ISSUE_I2C:    return F("I2C communication error");
    case AS5600Encoder::ISSUE_JUMP:   return F("impossible angle jump");
    case AS5600Encoder::ISSUE_MAGNET: return F("magnet not detected");
  }
  return F("?");
}

bool AS5600Encoder::begin(EncoderConfig* cfg) {
  cfg_ = cfg;
  resync();
  return isConnected();
}

bool AS5600Encoder::isConnected() {
  Wire.beginTransmission(I2C_ADDR);
  const bool ok = Wire.endTransmission() == 0;
  if (Wire.getWireTimeoutFlag()) { Wire.clearWireTimeoutFlag(); return false; }
  return ok;
}

bool AS5600Encoder::readRegisters(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(I2C_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    Wire.clearWireTimeoutFlag();
    errors_++;
    return false;
  }
  const uint8_t got = Wire.requestFrom((uint8_t)I2C_ADDR, n);
  if (got != n || Wire.getWireTimeoutFlag()) {
    while (Wire.available()) Wire.read();
    Wire.clearWireTimeoutFlag();
    errors_++;
    return false;
  }
  for (uint8_t i = 0; i < n; ++i) buf[i] = (uint8_t)Wire.read();
  return true;
}

int16_t AS5600Encoder::readRawAngle() {
  uint8_t b[2];
  if (!readRegisters(REG_RAW_ANGLE, b, 2)) return -1;
  return (int16_t)(((uint16_t)(b[0] & 0x0F) << 8) | b[1]);
}

uint8_t AS5600Encoder::agc() {
  uint8_t v = 0;
  readRegisters(REG_AGC, &v, 1);
  return v;
}

uint16_t AS5600Encoder::relative(uint16_t raw) const {
  uint16_t rel = (uint16_t)(raw - cfg_->zeroOffset) & 0x0FFF;  // modulo 4096
  if (cfg_->inverted) rel = (uint16_t)(4096 - rel) & 0x0FFF;
  return rel;
}

float AS5600Encoder::readDegrees() {
  const int16_t raw = readRawAngle();
  if (raw < 0) return NAN;
  return relative((uint16_t)raw) * COUNTS_TO_DEG;
}

void AS5600Encoder::setZeroOffset(uint16_t raw) {
  cfg_->zeroOffset = raw & 0x0FFF;
  resync();
}

void AS5600Encoder::setDirection(bool inverted) {
  cfg_->inverted = inverted ? 1 : 0;
  resync();
}

void AS5600Encoder::resync() {
  initialised_ = false;
  jumpRun_ = 0;
}

float AS5600Encoder::wrap180(float deg) {
  while (deg > 180.0f) deg -= 360.0f;
  while (deg <= -180.0f) deg += 360.0f;
  return deg;
}

void AS5600Encoder::markGood() {
  if (badCount_ > 0) badCount_--;
  if (goodCount_ < 255) goodCount_++;
  if (!valid_ && badCount_ == 0 && goodCount_ >= SENSOR_RECOVER_COUNT) valid_ = true;
}

void AS5600Encoder::markBad(Issue issue) {
  issue_ = issue;
  goodCount_ = 0;
  if (badCount_ < 255) badCount_++;
  if (badCount_ >= SENSOR_FAULT_COUNT) valid_ = false;
}

void AS5600Encoder::update() {
  const int16_t raw = readRawAngle();
  if (raw < 0) { lastReadOk_ = false; markBad(ISSUE_I2C); return; }
  lastReadOk_ = true;
  lastRaw_ = (uint16_t)raw;
  const uint16_t rel = relative((uint16_t)raw);

  if (!initialised_) {
    // Start-up: map the single-turn reading to (-180, 180]. The configured
    // base range must therefore lie within +-180 deg of the zero position.
    accum_ = (rel > 2048) ? (int32_t)rel - 4096 : (int32_t)rel;
    lastRel_ = rel;
    angle_ = accum_ * COUNTS_TO_DEG;
    filtered_ = angle_;
    initialised_ = true;
    markGood();
    return;
  }

  // Shortest-path difference handles the 4095 -> 0 wrap-around.
  int16_t d = (int16_t)rel - (int16_t)lastRel_;
  if (d > 2048) d -= 4096;
  else if (d < -2048) d += 4096;

  if (abs(d) > ENC_MAX_JUMP_COUNTS) {
    markBad(ISSUE_JUMP);
    if (++jumpRun_ >= ENC_JUMP_RESYNC) resync();
    return;
  }
  jumpRun_ = 0;
  lastRel_ = rel;
  accum_ += d;
  angle_ = accum_ * COUNTS_TO_DEG;
  filtered_ += ENC_FILTER_ALPHA * (angle_ - filtered_);
  markGood();
}

void AS5600Encoder::updateStatus() {
  uint8_t st;
  if (!readRegisters(REG_STATUS, &st, 1)) { lastReadOk_ = false; markBad(ISSUE_I2C); return; }
  status_ = st;
  magnetOk_ = (st & STATUS_MD) != 0;
  if (!magnetOk_) issue_ = ISSUE_MAGNET;
}
