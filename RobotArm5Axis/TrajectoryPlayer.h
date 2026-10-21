// =============================================================================
// TrajectoryPlayer - validates a stored trajectory completely, then streams it
// and produces the time-interpolated joint TARGETS. It never touches actuators;
// the RobotController feeds the targets into the five closed-loop controllers.
// The storage medium is abstracted by TrajectorySource (SD card CSV file or
// internal EEPROM).
//
// Phases:
//   VALIDATING     whole trajectory checked once (time-sliced, no motion yet)
//   MOVE_TO_START  controllers ramp (speed-limited) to the first sample
//   RUNNING        sample pair (A,B) in RAM, linear interpolation at loop rate
//   SETTLING       hold final sample until all axes are at target (or timeout)
//   DONE / FAILED
// RAM use: two samples, independent of trajectory length.
// =============================================================================
#ifndef TRAJECTORY_PLAYER_H
#define TRAJECTORY_PLAYER_H

#include <Arduino.h>
#include "Types.h"
#include "TrajectorySource.h"

class TrajectoryPlayer {
public:
  enum Phase : uint8_t { PH_IDLE, PH_VALIDATING, PH_MOVE_TO_START, PH_RUNNING, PH_SETTLING, PH_DONE, PH_FAILED };

  bool start(TrajectorySource* src, const float qMin[NUM_JOINTS], const float qMax[NUM_JOINTS]);
  Phase update(uint32_t now, bool allAtTarget);
  void abort();                                  // close source, back to PH_IDLE

  Phase phase() const { return phase_; }
  bool isActive() const { return phase_ >= PH_VALIDATING && phase_ <= PH_SETTLING; }
  bool targetsValid() const { return phase_ >= PH_MOVE_TO_START && phase_ <= PH_SETTLING; }
  const float* targets() const { return target_; }
  const char* fileName() const { return src_ ? src_->name() : ""; }
  FaultCode failure() const { return failCode_; }
  const __FlashStringHelper* failReason() const { return failReason_; }
  uint32_t failLine() const { return src_ ? src_->position() : 0; }
  uint32_t totalSamples() const { return stats_.count; }
  uint32_t playedSamples() const { return played_; }
  uint32_t clampedSamples() const { return stats_.clamped; }
  uint32_t durationMs() const { return stats_.lastT; }
  bool settleTimedOut() const { return settleTimedOut_; }

private:
  void fail(FaultCode code, const __FlashStringHelper* why);
  void setTargets(const float* q);

  TrajectorySource* src_ = nullptr;
  TrajectorySource::Stats stats_ = {0, 0, 0};
  Phase phase_ = PH_IDLE;
  float qMin_[NUM_JOINTS];
  float qMax_[NUM_JOINTS];
  float target_[NUM_JOINTS];
  TrajSample a_;
  TrajSample b_;
  uint32_t t0_ = 0;       // millis() when RUNNING started
  uint32_t tStart_ = 0;   // recorded timestamp of the first sample
  uint32_t phaseStartMs_ = 0;
  uint32_t stableSinceMs_ = 0;
  bool stable_ = false;
  bool settleTimedOut_ = false;
  uint32_t played_ = 0;
  FaultCode failCode_ = FAULT_NONE;
  const __FlashStringHelper* failReason_ = nullptr;
};

#endif
