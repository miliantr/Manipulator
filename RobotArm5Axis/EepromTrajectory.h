// =============================================================================
// EepromTrajectory - one compact trajectory in the Mega's internal EEPROM
// (the "Arduino" recording medium, selected with keypad B).
//
// Layout at EEPROM_TRAJ_ADDR:
//   header (16 B) : magic "TRJE", version, periodMs, sampleCount, CRC16 of the data
//   sample 0      : 5 x int16, 0.1 deg
//   samples 1..n  : 5 x int8 change since the previous sample, 0.25 deg per step
// The encoder tracks the quantised value it has stored (integer arithmetic in
// 0.05 deg units), so rounding errors never accumulate. A change larger than
// +-31.75 deg per sample (> 635 deg/s at 20 Hz) is caught up over the next samples.
// Capacity: 1 + (3584 - 26) / 5 = 712 samples = 35.6 s at 20 Hz.
//
// EEPROM programming takes ~3.4 ms per byte, so recording never waits for it:
// bytes go into a small queue and service() starts the next byte write only
// when the previous one has finished. The header (with the magic) is written
// last, after the data has been verified - an interrupted recording never
// looks valid. Starting a new recording invalidates the stored one.
// =============================================================================
#ifndef EEPROM_TRAJECTORY_H
#define EEPROM_TRAJECTORY_H

#include <Arduino.h>
#include "Config.h"
#include "TrajectorySource.h"

class EepromTrajectory : public TrajectorySource {
public:
  enum RecResult : uint8_t { REC_OK, REC_FULL, REC_OVERRUN };
  enum FinishResult : uint8_t { FIN_OK, FIN_TOO_SHORT, FIN_VERIFY_FAILED };

  static uint16_t capacity();

  // ---- recording ----------------------------------------------------------
  void beginRecording(uint16_t periodMs, uint32_t now);
  RecResult update(uint32_t now, const float q[NUM_JOINTS]);
  void service();                        // every loop: program queued bytes
  FinishResult finishRecording();        // drain (<0.25 s), verify, write header
  void abortRecording();
  bool isRecording() const { return recording_; }
  uint16_t recordedSamples() const { return recCount_; }
  uint16_t periodMs() const { return period_; }

  // ---- stored trajectory ----------------------------------------------------
  bool readHeader(uint16_t* count, uint16_t* periodMs) const;   // plausible header?

  // ---- TrajectorySource -----------------------------------------------------
  bool open() override;
  Check validateStep(Stats& st, const float* qMin, const float* qMax) override;
  bool rewind() override;
  Next next(TrajSample& s) override;
  void close() override {}
  const char* name() const override { return "Arduino EEPROM"; }
  uint32_t position() const override { return idx_; }

private:
  struct Header {
    uint32_t magic;
    uint8_t version;
    uint8_t reserved;
    uint16_t periodMs;
    uint16_t count;
    uint16_t crc;
    uint8_t pad[4];
  };
  bool enqueue(uint8_t b);
  void decode(uint16_t index, int& addr, int32_t* recon, TrajSample& s) const;

  // recording
  bool recording_ = false;
  uint8_t q_[EEPROM_WRITE_QUEUE];
  uint8_t qHead_ = 0, qCount_ = 0;
  int writeAddr_ = 0;
  uint16_t crc_ = 0xFFFF;
  uint16_t recCount_ = 0;
  uint16_t period_ = EEPROM_SAMPLE_PERIOD_MS;
  uint32_t nextMs_ = 0;
  int32_t recon_[NUM_JOINTS];            // encoder's copy of the stored values (0.05 deg)

  // playback / validation
  Header hdr_;
  uint16_t idx_ = 0;
  int readAddr_ = 0;
  int32_t playRecon_[NUM_JOINTS];
  uint16_t vIdx_ = 0;
  int vAddr_ = 0;
  uint16_t vCrc_ = 0xFFFF;
};

#endif
