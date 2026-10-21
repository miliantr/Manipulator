#include "TrajectoryPlayer.h"

bool TrajectoryPlayer::start(TrajectorySource* src, const float qMin[NUM_JOINTS], const float qMax[NUM_JOINTS]) {
  abort();
  src_ = src;
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) { qMin_[j] = qMin[j]; qMax_[j] = qMax[j]; }
  failCode_ = FAULT_NONE;
  failReason_ = nullptr;
  stats_ = {0, 0, 0};
  played_ = 0;
  settleTimedOut_ = false;
  if (!src_->open()) {
    failCode_ = src_->failCode();
    failReason_ = src_->failReason();
    phase_ = PH_FAILED;
    return false;
  }
  phase_ = PH_VALIDATING;
  return true;
}

void TrajectoryPlayer::abort() {
  if (src_) src_->close();
  phase_ = PH_IDLE;
}

void TrajectoryPlayer::fail(FaultCode code, const __FlashStringHelper* why) {
  if (src_) src_->close();
  failCode_ = code;
  failReason_ = why;
  phase_ = PH_FAILED;
}

void TrajectoryPlayer::setTargets(const float* q) {
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) {
    float v = q[j];
    if (v < qMin_[j]) v = qMin_[j];
    if (v > qMax_[j]) v = qMax_[j];
    target_[j] = v;
  }
}

TrajectoryPlayer::Phase TrajectoryPlayer::update(uint32_t now, bool allAtTarget) {
  switch (phase_) {
    case PH_VALIDATING: {
      const TrajectorySource::Check c = src_->validateStep(stats_, qMin_, qMax_);
      if (c == TrajectorySource::CHK_FAIL) { fail(src_->failCode(), src_->failReason()); break; }
      if (c == TrajectorySource::CHK_BUSY) break;
      // Valid: rewind and load the first sample.
      if (!src_->rewind()) { fail(FAULT_SD_READ, F("rewind failed")); break; }
      if (src_->next(a_) != TrajectorySource::NX_SAMPLE) { fail(FAULT_TRAJ_CORRUPT, F("cannot re-read first sample")); break; }
      setTargets(a_.q);
      played_ = 1;
      stable_ = false;
      phaseStartMs_ = now;
      phase_ = PH_MOVE_TO_START;
      break;
    }

    case PH_MOVE_TO_START:
      if (allAtTarget) {
        if (!stable_) { stable_ = true; stableSinceMs_ = now; }
        else if (now - stableSinceMs_ >= PLAY_START_STABLE_MS) {
          const TrajectorySource::Next nx = src_->next(b_);
          if (nx == TrajectorySource::NX_IO) { fail(FAULT_SD_READ, F("read error")); break; }
          if (nx != TrajectorySource::NX_SAMPLE || b_.t <= a_.t) { fail(FAULT_TRAJ_CORRUPT, F("second sample invalid")); break; }
          t0_ = now;
          tStart_ = a_.t;
          phase_ = PH_RUNNING;
          break;
        }
      } else {
        stable_ = false;
      }
      if (now - phaseStartMs_ > PLAY_START_TIMEOUT_MS) fail(FAULT_START_TIMEOUT, F("start position not reached"));
      break;

    case PH_RUNNING: {
      // Playback clock, aligned to the first sample's recorded timestamp.
      const uint32_t tp = tStart_ + (now - t0_);
      uint8_t guard = 0;
      while (tp >= b_.t) {
        a_ = b_;
        played_++;
        const TrajectorySource::Next nx = src_->next(b_);
        if (nx == TrajectorySource::NX_END) {
          setTargets(a_.q);           // hold the final recorded pose
          phaseStartMs_ = now;
          phase_ = PH_SETTLING;
          return phase_;
        }
        if (nx == TrajectorySource::NX_IO) { fail(FAULT_SD_READ, F("read error during playback")); return phase_; }
        if (nx == TrajectorySource::NX_CORRUPT || b_.t <= a_.t) { fail(FAULT_TRAJ_CORRUPT, F("corrupt data during playback")); return phase_; }
        if (++guard >= 50) break;      // bounded work per loop pass after a long stall
      }
      // Linear interpolation between the two buffered samples.
      float f = (float)(tp - a_.t) / (float)(b_.t - a_.t);
      if (f < 0.0f) f = 0.0f;
      if (f > 1.0f) f = 1.0f;
      float q[NUM_JOINTS];
      for (uint8_t j = 0; j < NUM_JOINTS; ++j) q[j] = a_.q[j] + f * (b_.q[j] - a_.q[j]);
      setTargets(q);
      break;
    }

    case PH_SETTLING:
      if (allAtTarget || now - phaseStartMs_ > PLAY_SETTLE_TIMEOUT_MS) {
        settleTimedOut_ = !allAtTarget;
        src_->close();
        phase_ = PH_DONE;
      }
      break;

    default:
      break;
  }
  return phase_;
}
