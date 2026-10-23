// =============================================================================
// Config.h - pin map, timing, safety constants and default (UNCALIBRATED)
//            parameters for the 5-axis teaching-and-playback manipulator.
//
// Every value marked [HW] depends on the real hardware and MUST be verified /
// calibrated. Every value marked [TUNE] is a controller parameter that is safe
// as a starting point but should be tuned on the real robot.
// =============================================================================
#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

#define FW_NAME    "5-AXIS ROBOT CONTROLLER"
#define FW_VERSION "1.0.0"

// -----------------------------------------------------------------------------
// Pin map - Arduino Mega 2560 (TB6600 on D5..D7, servos 1/2 on D10/D11)
// -----------------------------------------------------------------------------
static const uint8_t PIN_SERVO[4]       = {10, 11, 8, 9};    // continuous-rotation servos 1..4
static const uint8_t PIN_POT[4]         = {A0, A1, A2, A3};  // joint position pots
static const uint8_t PIN_STEP           = 5;                 // TB6600 PUL+  (PE3; Timer3 OC3A unused)
static const uint8_t PIN_DIR            = 6;                 // TB6600 DIR+  (PH3)
static const uint8_t PIN_ENABLE         = 7;                 // TB6600 ENA+  (PH4)

// TB6600 inputs are optocouplers (PUL+/PUL-, DIR+/DIR-, ENA+/ENA-).
// Recommended "common cathode" wiring: PUL-, DIR-, ENA- to Mega GND and
// PUL+ = D5, DIR+ = D6, ENA+ = D7. A HIGH pin then switches the optocoupler
// on; ENA on = driver OFF (motor free), so ENA HIGH = disabled.
// "Common anode" wiring (PUL+, DIR+, ENA+ to 5 V; PUL-, DIR-, ENA- to the
// pins) inverts every level: set this to true for it.
// ENA must be connected: without it the driver is always on and a stop
// cannot release the motor.
static const bool    STEPPER_COMMON_ANODE = false;
static const uint8_t STEPPER_ENA_OFF    = STEPPER_COMMON_ANODE ? LOW : HIGH;  // driver disabled
static const uint8_t STEPPER_ENA_ON     = STEPPER_COMMON_ANODE ? HIGH : LOW;  // driver enabled
static const uint8_t STEPPER_PUL_IDLE   = STEPPER_COMMON_ANODE ? HIGH : LOW;
static const uint8_t STEPPER_PULSE_US   = 5;    // TB6600 needs >= 2.5 us (optocoupler)
static const uint8_t PIN_SD_CS          = 53;                // SD chip select = hardware SS
static const uint8_t PIN_KEYPAD_ROWS[4] = {22, 23, 24, 25};
static const uint8_t PIN_KEYPAD_COLS[4] = {26, 27, 28, 29};
// I2C (AS5600): SDA = D20, SCL = D21 - hardware TWI, used through Wire.
// SPI (microSD): MOSI = D51, MISO = D50, SCK = D52 - hardware SPI, used through SD.

// -----------------------------------------------------------------------------
// Joint indexing: index 0..3 = Joint 1..4 (servo + pot), index 4 = Joint 5 (base)
// -----------------------------------------------------------------------------
static const uint8_t NUM_SERVO_JOINTS = 4;
static const uint8_t NUM_JOINTS       = 5;
static const uint8_t BASE_JOINT       = 4;

// -----------------------------------------------------------------------------
// Scheduler periods
// -----------------------------------------------------------------------------
static const uint16_t SENSOR_PERIOD_MS          = 2;    // pots + AS5600 sampling (500 Hz)
static const uint16_t ENCODER_STATUS_PERIOD_MS  = 50;   // AS5600 magnet status check
static const uint16_t SERVO_CONTROL_PERIOD_MS   = 20;   // = servo frame period (50 Hz)
static const uint16_t BASE_CONTROL_PERIOD_MS    = 10;   // base outer loop (100 Hz)
static const uint16_t STEPPER_PROFILE_PERIOD_US = 1000; // stepper speed/accel profile (1 kHz)

// -----------------------------------------------------------------------------
// Teaching / SD
// -----------------------------------------------------------------------------
static const uint16_t DEFAULT_SAMPLE_PERIOD_MS = 20;    // 50 Hz, runtime-configurable ("period")
static const uint16_t MIN_SAMPLE_PERIOD_MS     = 10;
static const uint16_t MAX_SAMPLE_PERIOD_MS     = 1000;
static const uint16_t SD_FLUSH_INTERVAL_MS     = 1000;  // bounded data loss on power failure
static const uint32_t SD_SPI_CLOCK_HZ          = 1000000UL; // SD data clock after init. Recording
                                                            // needs ~2.3 kB/s; 1 MHz (~100 kB/s) leaves
                                                            // margin for jumper wires / level shifters
                                                            // (library default is 4 MHz)
static const uint32_t MAX_RECORDING_MS         = 30UL * 60UL * 1000UL; // 30 min safety cap
static const uint8_t  TRAJ_FORMAT_VERSION      = 1;
static const uint8_t  TRAJ_LINE_MAX            = 96;    // max CSV line incl. terminator
static const float    TRAJ_ABS_ANGLE_MAX       = 1000.0f; // sanity bound for parsed angles
static const uint16_t TRAJ_MAX_GAP_MS          = 2000;  // max allowed time gap between samples

// -----------------------------------------------------------------------------
// Internal EEPROM layout (ATmega2560: 4096 bytes) and the "Arduino" medium
//   0    .. 479   calibration record (CalibrationStore, static_assert-checked)
//   480  .. 483   settings: selected recording medium
//   512  .. 4095  one compact trajectory (EepromTrajectory)
// -----------------------------------------------------------------------------
static const int      EEPROM_CAL_ADDR          = 0;
static const int      EEPROM_SETTINGS_ADDR     = 480;
static const int      EEPROM_TRAJ_ADDR         = 512;
static const int      EEPROM_TRAJ_END          = 4096;  // E2END + 1 on the Mega 2560
static const uint16_t EEPROM_SAMPLE_PERIOD_MS  = 50;    // 20 Hz: 5 B/sample -> 100 B/s,
                                                        // below the ~290 B/s EEPROM write rate
static const uint8_t  EEPROM_WRITE_QUEUE       = 64;    // bytes waiting to be programmed

// -----------------------------------------------------------------------------
// Potentiometer sensor validation / filtering
// -----------------------------------------------------------------------------
static const float   POT_FILTER_ALPHA     = 0.30f; // EMA weight of a new sample
static const int16_t POT_RAIL_LOW         = 2;     // <= : wiper open / shorted to GND
static const int16_t POT_RAIL_HIGH        = 1021;  // >= : wiper shorted to VCC
static const int16_t POT_RAIL_CAL_TOL     = 3;     // calibration point this close to a rail
                                                   // = joint range really ends at 0/1023
static const int16_t POT_RANGE_MARGIN     = 25;    // counts allowed outside calibrated range
static const float   POT_MIN_COUNTS_PER_DEG = 2.0f; // "cal pot" warns below this resolution
static const float   POT_MAX_NOISE_DEG    = 1.5f;  // "cal pot" warns above this noise
static const int16_t POT_MAX_JUMP         = 60;    // counts per 2 ms - physically impossible
static const uint8_t POT_JUMP_RESYNC      = 10;    // consecutive jumps -> accept new level
static const uint8_t SENSOR_FAULT_COUNT   = 25;    // leaky bad-sample counter threshold
static const uint8_t SENSOR_RECOVER_COUNT = 50;    // good samples needed to become valid

// -----------------------------------------------------------------------------
// AS5600
// -----------------------------------------------------------------------------
static const uint32_t ENC_I2C_CLOCK_HZ     = 100000UL; // robust default for module wiring
static const uint32_t ENC_I2C_TIMEOUT_US   = 3000UL;   // Wire never hangs forever
static const float    ENC_FILTER_ALPHA     = 0.50f;    // light: filter lag is inside the loop
static const int16_t  ENC_MAX_JUMP_COUNTS  = 200;      // 17.6 deg per 2 ms - impossible
static const uint8_t  ENC_JUMP_RESYNC      = 10;

// -----------------------------------------------------------------------------
// Servo closed loop
// -----------------------------------------------------------------------------
static const uint16_t SERVO_PWM_ABS_MIN     = 544;   // hard bounds for any command (us) =
static const uint16_t SERVO_PWM_ABS_MAX     = 2400;  // Servo::write(0..180) range of the library
static const int16_t  SERVO_PWM_SLEW_US     = 20;    // max effort increase per control cycle
static const float    SERVO_REENGAGE_FACTOR = 2.0f;  // deadband hysteresis
static const float    SERVO_TRACKING_DEG_S  = 0.5f;  // target faster than this = "moving"
static const float    SERVO_MOVING_DEG_S    = 2.0f;  // joint faster than this = moving
static const float    SERVO_BOOST_RATE_US_S = 150.0f; // stiction compensation: extra effort
static const float    SERVO_BOOST_MAX_US    = 300.0f; //   grows while the joint is stuck,
static const float    SERVO_BOOST_DECAY_US_S = 300.0f; //  decays once it moves
static const uint16_t SERVO_STUCK_MS        = 200;   // no motion this long = stuck
static const uint16_t SERVO_RELEASE_MS      = 60;    // stop pulses before detaching (>= 2 frames)
static const uint32_t SERVO_RAW_TIMEOUT_MS  = 10000; // open-loop diagnostic auto-stop

// -----------------------------------------------------------------------------
// Safety watchdogs (all axes)
// -----------------------------------------------------------------------------
static const uint16_t STALL_WINDOW_MS       = 2500;
static const float    STALL_MIN_MOVE_DEG    = 1.0f;
static const float    STALL_ERR_FACTOR      = 3.0f;  // only when |err| > factor*deadband
static const float    FOLLOW_ERR_MAX_DEG    = 30.0f;
static const uint16_t FOLLOW_ERR_TIME_MS    = 3000;
static const float    LIMIT_VIOLATION_DEG   = 5.0f;  // actual beyond limit by this -> fault
static const float    AT_TARGET_FACTOR      = 2.0f;  // "at target" = |err| <= factor*deadband

// -----------------------------------------------------------------------------
// Stepper (TB6600) step generation - Timer3, CTC mode 12 (TOP = ICR3), clk/64
// -----------------------------------------------------------------------------
static const float    STEPPER_TIMER_HZ     = 250000.0f; // 16 MHz / 64
static const float    STEPPER_MIN_SPS      = 20.0f;     // slowest pulse rate (crawl)
static const float    STEPPER_ABS_MAX_SPS  = 4000.0f;   // absolute ceiling, any config
static const float    STEPPER_LIMIT_MARGIN_DEG = 3.0f;  // step-counter backstop beyond limits
static const float    STEP_MISMATCH_DEG    = 12.0f;     // step count vs AS5600 disagreement
static const float    BASE_FF_HOLD_DEG_S   = 0.5f;      // ff below this counts as "static"

// -----------------------------------------------------------------------------
// Playback
// -----------------------------------------------------------------------------
static const uint16_t PLAY_VALIDATE_BUDGET_US = 3000;   // per loop pass while validating
static const uint32_t PLAY_START_TIMEOUT_MS   = 30000;  // reach first sample within this
static const uint16_t PLAY_START_STABLE_MS    = 300;
static const uint16_t PLAY_SETTLE_TIMEOUT_MS  = 3000;

// -----------------------------------------------------------------------------
// Servo calibration ("cal servo N"), modelled on a manual write(90)/write(100) test:
//  1. find a still pulse (start at the stored stop pulse, bracket if it creeps)
//  2. ramp the pulse slowly up until the joint has moved 2 deg, brake, rest
//  3. the same downwards  -> direction + breakaway effort per direction
//  4. short speed tests in both directions -> velocity feed-forward gain
// -----------------------------------------------------------------------------
static const uint16_t SCAL_SETTLE_MS       = 150;
static const uint16_t SCAL_TEST_MS         = 800;   // still/creep test window
static const float    SCAL_STILL_DEG_S     = 1.0f;  // slower than this = still
static const float    SCAL_TEST_TRAVEL_DEG = 3.0f;  // a creep test ends once moved this far
static const uint8_t  SCAL_NEUTRAL_STEP_US = 10;
static const uint8_t  SCAL_NEUTRAL_RANGE_US = 150;
static const float    SCAL_MOVE_DEG        = 2.0f;  // a ramp ends once the joint moved this far
static const float    SCAL_START_DEG       = 0.8f;  // ... breakaway = pulse when it first moved this far
static const uint8_t  SCAL_RAMP_STEP_US    = 4;
static const uint16_t SCAL_RAMP_STEP_MS    = 120;   // ramp rate ~33 us/s
static const uint16_t SCAL_RAMP_MAX_US     = 300;
static const uint16_t SCAL_BRAKE_MAX_MS    = 200;   // counter-pulse after a ramp detected motion
static const uint16_t SCAL_REST_MS         = 400;   // still = moved < SCAL_REST_TOL_DEG in this time
static const float    SCAL_REST_TOL_DEG    = 0.5f;
static const uint16_t SCAL_REST_TIMEOUT_MS = 4000;
static const uint8_t  SCAL_GAIN_US         = 40;    // speed test: breakaway + 40 us
static const uint16_t SCAL_GAIN_MS         = 300;
static const float    SCAL_GAIN_TRAVEL_DEG = 8.0f;
static const float    SCAL_FF_GAIN_MAX     = 2.5f;  // us per deg/s; higher = unreliable test
static const float    SCAL_GUARD_DEG       = 3.0f;  // keep this far from the limits

// -----------------------------------------------------------------------------
// Base stepper self-calibration ("cal step auto")
// -----------------------------------------------------------------------------
static const float    BCAL_TRAVEL_DEG      = 10.0f; // move until the AS5600 saw this much
static const int32_t  BCAL_MAX_STEPS       = 4000;  // give up after this many steps
static const float    BCAL_SPEED_SPS       = 200.0f;
static const float    BCAL_ACCEL_SPS2      = 400.0f;
static const float    BCAL_ROOM_DEG        = 12.0f; // needs this much room to the limit

// -----------------------------------------------------------------------------
// Console
// -----------------------------------------------------------------------------
static const uint8_t SERIAL_LINE_MAX = 64;
static const uint8_t SERIAL_MAX_TOKENS = 6;

// -----------------------------------------------------------------------------
// Calibration completeness flags (stored in EEPROM)
// -----------------------------------------------------------------------------
#define CAL_POT(n)    ((uint16_t)(1u << (n)))         // pot n two-point calibrated
#define CAL_SERVO(n)  ((uint16_t)(1u << (4 + (n))))   // servo n stop/direction/effort known
#define CAL_ENC_ZERO  ((uint16_t)(1u << 8))           // AS5600 zero set
#define CAL_STEPPER   ((uint16_t)(1u << 9))           // steps per degree known (cal step auto)
#define CAL_LIMIT(j)  ((uint16_t)(1u << (10 + (j))))  // joint j limits set explicitly
#define CAL_ALL       ((uint16_t)0x7FFF)

#endif // CONFIG_H
