#include "EepromTrajectory.h"
#include <EEPROM.h>
#include <stddef.h>

static const uint32_t TRJ_MAGIC   = 0x454A5254UL;   // "TRJE"
static const uint8_t  TRJ_VERSION = 1;
static const int HDR_ADDR   = EEPROM_TRAJ_ADDR;
static const int DATA_ADDR  = EEPROM_TRAJ_ADDR + 16;
static const int FIRST_SIZE = NUM_JOINTS * 2;      // sample 0: int16 per joint
static const int DELTA_SIZE = NUM_JOINTS;          // later samples: int8 per joint
static const int32_t UNITS_PER_DEG = 20;           // internal unit 0.05 deg
static const int32_t DELTA_UNIT    = 5;            // 0.25 deg

static uint16_t crcStep(uint16_t crc, uint8_t b) {
  crc ^= (uint16_t)b << 8;
  for (uint8_t i = 0; i < 8; ++i) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  return crc;
}
static int32_t roundDiv(int32_t a, int32_t b) { return a >= 0 ? (a + b / 2) / b : -((-a + b / 2) / b); }
static int32_t toUnits(float deg) {
  const float v = deg * (float)UNITS_PER_DEG;
  return (int32_t)(v >= 0 ? v + 0.5f : v - 0.5f);
}

uint16_t EepromTrajectory::capacity() {
  return (uint16_t)(1 + (EEPROM_TRAJ_END - DATA_ADDR - FIRST_SIZE) / DELTA_SIZE);
}

// =============================================================================
// Recording
// =============================================================================
void EepromTrajectory::beginRecording(uint16_t periodMs, uint32_t now) {
  // Invalidate the stored trajectory first (4 bytes, ~14 ms): an interrupted
  // recording must never be mistaken for a valid one.
  for (uint8_t i = 0; i < 4; ++i) EEPROM.update(HDR_ADDR + i, 0);
  recording_ = true;
  qHead_ = qCount_ = 0;
  writeAddr_ = DATA_ADDR;
  crc_ = 0xFFFF;
  recCount_ = 0;
  period_ = periodMs;
  nextMs_ = now;
}

bool EepromTrajectory::enqueue(uint8_t b) {
  if (qCount_ >= EEPROM_WRITE_QUEUE) return false;
  q_[(uint8_t)((qHead_ + qCount_) % EEPROM_WRITE_QUEUE)] = b;
  qCount_++;
  crc_ = crcStep(crc_, b);
  return true;
}

void EepromTrajectory::service() {
  // Start at most one byte write; skip bytes that already hold the right value.
  while (qCount_ && eeprom_is_ready()) {
    const uint8_t b = q_[qHead_];
    const int addr = writeAddr_++;
    qHead_ = (uint8_t)((qHead_ + 1) % EEPROM_WRITE_QUEUE);
    qCount_--;
    if (EEPROM.read(addr) != b) {
      EEPROM.write(addr, b);   // returns immediately; the byte programs in ~3.4 ms
      break;
    }
  }
}

EepromTrajectory::RecResult EepromTrajectory::update(uint32_t now, const float q[NUM_JOINTS]) {
  if (!recording_) return REC_OK;
  if ((int32_t)(now - nextMs_) < 0) return REC_OK;
  if (now - nextMs_ >= period_) nextMs_ = now + period_;   // late: keep the grid, no catch-up burst
  else nextMs_ += period_;
  if (recCount_ >= capacity()) return REC_FULL;

  const uint8_t need = recCount_ == 0 ? FIRST_SIZE : DELTA_SIZE;
  if ((uint8_t)(EEPROM_WRITE_QUEUE - qCount_) < need) return REC_OVERRUN;

  for (uint8_t j = 0; j < NUM_JOINTS; ++j) {
    if (recCount_ == 0) {
      int32_t v10 = roundDiv(toUnits(q[j]), 2);              // 0.1 deg
      if (v10 > 32767) v10 = 32767;
      if (v10 < -32767) v10 = -32767;
      const uint16_t u = (uint16_t)(int16_t)v10;
      enqueue((uint8_t)(u & 0xFF));
      enqueue((uint8_t)(u >> 8));
      recon_[j] = v10 * 2;
    } else {
      int32_t d = roundDiv(toUnits(q[j]) - recon_[j], DELTA_UNIT);
      if (d > 127) d = 127;
      if (d < -127) d = -127;
      enqueue((uint8_t)(int8_t)d);
      recon_[j] += d * DELTA_UNIT;
    }
  }
  recCount_++;
  return recCount_ >= capacity() ? REC_FULL : REC_OK;
}

void EepromTrajectory::abortRecording() {
  recording_ = false;
  qCount_ = 0;          // header stays invalid
}

EepromTrajectory::FinishResult EepromTrajectory::finishRecording() {
  recording_ = false;
  if (recCount_ < 2) { qCount_ = 0; return FIN_TOO_SHORT; }
  while (qCount_) service();                    // bounded: <= 64 bytes * 3.4 ms

  // Verify the data actually stored before publishing the header.
  const int end = DATA_ADDR + FIRST_SIZE + (int)(recCount_ - 1) * DELTA_SIZE;
  uint16_t crc = 0xFFFF;
  for (int a = DATA_ADDR; a < end; ++a) crc = crcStep(crc, EEPROM.read(a));
  if (crc != crc_) return FIN_VERIFY_FAILED;

  Header h;
  memset(&h, 0, sizeof(h));
  h.magic = TRJ_MAGIC;
  h.version = TRJ_VERSION;
  h.periodMs = period_;
  h.count = recCount_;
  h.crc = crc_;
  const uint8_t* p = reinterpret_cast<const uint8_t*>(&h);
  for (uint8_t i = 4; i < sizeof(h); ++i) EEPROM.update(HDR_ADDR + i, p[i]);   // fields first,
  for (uint8_t i = 0; i < 4; ++i) EEPROM.update(HDR_ADDR + i, p[i]);            // magic last

  uint16_t count, per;
  return readHeader(&count, &per) && count == recCount_ ? FIN_OK : FIN_VERIFY_FAILED;
}

// =============================================================================
// Stored trajectory
// =============================================================================
bool EepromTrajectory::readHeader(uint16_t* count, uint16_t* periodMs) const {
  Header h;
  EEPROM.get(HDR_ADDR, h);
  if (h.magic != TRJ_MAGIC || h.version != TRJ_VERSION) return false;
  if (h.count < 2 || h.count > capacity() || h.periodMs == 0) return false;
  if (count) *count = h.count;
  if (periodMs) *periodMs = h.periodMs;
  return true;
}

void EepromTrajectory::decode(uint16_t index, int& addr, int32_t* recon, TrajSample& s) const {
  for (uint8_t j = 0; j < NUM_JOINTS; ++j) {
    if (index == 0) {
      const uint16_t u = (uint16_t)EEPROM.read(addr) | ((uint16_t)EEPROM.read(addr + 1) << 8);
      addr += 2;
      recon[j] = (int32_t)(int16_t)u * 2;
    } else {
      recon[j] += (int32_t)(int8_t)EEPROM.read(addr++) * DELTA_UNIT;
    }
    s.q[j] = (float)recon[j] / (float)UNITS_PER_DEG;
  }
  s.t = (uint32_t)index * hdr_.periodMs;
}

bool EepromTrajectory::open() {
  clearFail();
  EEPROM.get(HDR_ADDR, hdr_);
  if (!readHeader(nullptr, nullptr)) {
    fail(FAULT_TRAJ_CORRUPT, F("no valid trajectory stored in EEPROM"));
    return false;
  }
  vIdx_ = 0;
  vAddr_ = DATA_ADDR;
  vCrc_ = 0xFFFF;
  return rewind();
}

TrajectorySource::Check EepromTrajectory::validateStep(Stats& st, const float* qMin, const float* qMax) {
  TrajSample s;
  int32_t recon[NUM_JOINTS];
  // Decode in slices (EEPROM reads are fast, ~1 us/byte); CRC over the raw bytes.
  for (uint8_t n = 0; n < 100 && vIdx_ < hdr_.count; ++n, ++vIdx_) {
    const int start = vAddr_;
    if (vIdx_ > 0) for (uint8_t j = 0; j < NUM_JOINTS; ++j) recon[j] = playRecon_[j];
    decode(vIdx_, vAddr_, recon, s);
    for (int a = start; a < vAddr_; ++a) vCrc_ = crcStep(vCrc_, EEPROM.read(a));
    for (uint8_t j = 0; j < NUM_JOINTS; ++j) playRecon_[j] = recon[j];
    if (outsideLimits(s, qMin, qMax)) st.clamped++;
    st.count++;
    st.lastT = s.t;
  }
  if (vIdx_ < hdr_.count) return CHK_BUSY;
  if (vCrc_ != hdr_.crc) return fail(FAULT_TRAJ_CORRUPT, F("EEPROM trajectory corrupted (CRC mismatch)"));
  return CHK_OK;
}

bool EepromTrajectory::rewind() {
  idx_ = 0;
  readAddr_ = DATA_ADDR;
  return true;
}

TrajectorySource::Next EepromTrajectory::next(TrajSample& s) {
  if (idx_ >= hdr_.count) return NX_END;
  decode(idx_, readAddr_, playRecon_, s);
  idx_++;
  return NX_SAMPLE;
}
