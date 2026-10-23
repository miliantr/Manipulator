// Simulated physics of the manipulator, shared by all host simulations.
#pragma once
#include "Arduino.h"

struct ServoPlant {
  double theta, vel;
  int trueStop, dz;
  double gain;   // deg/s per us beyond the dead zone
  int sign;      // +1: pulse above neutral increases theta
  double r0, s;  // pot raw = r0 + s*theta
  int pin;
  bool blocked, potOpen;
  bool potFloat;  // wiper wire open without pull-down: random readings
  int loadUs;     // extra dead zone when moving towards +theta (lifting against gravity)
  bool stickSlip; // once moving upwards, only kineticLoadUs is needed (breakaway)
  int kineticLoadUs;
  double tau;     // velocity time constant (s), 0 = 0.04; large = heavy joint that coasts
};

struct BasePlant {
  double theta = 0;
  int dirSign = -1;                       // DIR HIGH turns the base negative (wiring)
  double spdTrue = 200.0 * 16 * 2 / 360;  // 200 spr, 1/16, 2:1 belt
  double slip = 0;                        // fraction of steps lost
  bool present = true, magnet = true;
  uint16_t mount = 1234;
  int encSign = -1;
  uint64_t steps = 0, lostSteps = 0;
};

extern ServoPlant sp[4];
// Stepper driver pins as wired on the robot (TB6600 PUL+, DIR+, ENA+).
static const uint8_t SIM_PIN_STEP = 5, SIM_PIN_DIR = 6, SIM_PIN_ENA = 7;
int sim_pin_level(uint8_t pin);
bool sim_driver_enabled();
extern int g_potSpike[4];   // noise spikes (contact/interference) per 1000 readings
extern long g_spikeCount[4];
extern int g_potNoise[4];   // +- raw counts of noise per pot (default 1)
extern BasePlant bp;

// Schedules f to run when simulated time reaches atUs (from inside sim_consume).
void sim_at(uint64_t atUs, std::function<void()> f);
extern char g_keyDown;   // key physically held on the simulated keypad (0 = none)
extern void (*g_timer3Isr)(void);
