// Plant model: 4 continuous-rotation servos with coupled pots, NEMA17 base
// with an AS5600 on the joint. Called by sim_core while simulated time runs.
#include "sim_plant.h"
#include "Servo.h"

ServoPlant sp[4] = {
  {135, 0, 1472, 9, 0.8, +1, 60, 3.2, 10, false, false},
  {135, 0, 1515, 6, 1.0, -1, 980, -3.1, 11, false, false},
  {135, 0, 1498, 12, 0.7, +1, 120, 2.9, 8, false, false},
  {135, 0, 1530, 8, 0.9, -1, 1000, -3.25, 9, false, false},
};
BasePlant bp;
int g_potNoise[4] = {1, 1, 1, 1};
int g_potSpike[4] = {0, 0, 0, 0};
long g_spikeCount[4] = {0, 0, 0, 0};

static std::mt19937 rng(7);
static int noise1() { return (int)(rng() % 3) - 1; }
static int noiseN(int n) { return n <= 0 ? 0 : (int)(rng() % (2 * n + 1)) - n; }

int plant_analog(uint8_t pin) {
  const int i = pin - 54;
  if (i < 0 || i > 3) return 0;
  if (sp[i].potOpen) return 0; // wiper open, pulled down
  if (sp[i].potFloat) return (int)(rng() % 1024);
  double raw = sp[i].r0 + sp[i].s * sp[i].theta + noiseN(g_potNoise[i]);
  if (g_potSpike[i] > 0 && (int)(rng() % 1000) < g_potSpike[i])
  { raw += (rng() % 2 ? 1 : -1) * (150 + (int)(rng() % 150)); g_spikeCount[i]++; }
  return (int)(std::max)(0.0, (std::min)(1023.0, std::round(raw)));
}

void plant_step(int dir, bool enabled) {
  if (!enabled) return;
  bp.steps++;
  if (bp.slip > 0 && (rng() % 1000) < bp.slip * 1000) { bp.lostSteps++; return; }
  bp.theta += bp.dirSign * dir / bp.spdTrue;
}

void plant_update(uint32_t us) {
  const double dt = us * 1e-6;
  for (auto& p : sp) {
    double vt = 0;
    if (g_servoAttached[p.pin]) {
      const int d = g_servoPulse[p.pin] - p.trueStop;
      const bool lifting = d * p.sign > 0;               // this pulse drives theta upwards
      const int load = !lifting ? 0 : (p.stickSlip && p.vel > 2.0) ? p.kineticLoadUs : p.loadUs;
      const int dz = p.dz + load;
      if (abs(d) > dz) vt = p.sign * p.gain * (d - (d > 0 ? dz : -dz));
      vt = (std::max)(-300.0, (std::min)(300.0, vt));
    }
    p.vel += (vt - p.vel) * (std::min)(1.0, dt / (p.tau > 0 ? p.tau : 0.04));
    if (p.blocked) p.vel = 0;
    p.theta += p.vel * dt;
    if (p.theta < 0) { p.theta = 0; p.vel = 0; }
    if (p.theta > 300) { p.theta = 300; p.vel = 0; }
  }
}

bool plant_as5600_present() { return bp.present; }
bool plant_magnet() { return bp.magnet; }
uint16_t plant_as5600_raw() {
  long v = std::lround(bp.encSign * bp.theta * 4096.0 / 360.0) + bp.mount + noise1();
  v %= 4096;
  if (v < 0) v += 4096;
  return (uint16_t)v;
}
