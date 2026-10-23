# 5-Axis Teaching-and-Playback Manipulator — Firmware Design

Target: **Arduino Mega 2560** · Firmware: `RobotArm5Axis/` (Arduino sketch, 37 files)
Build check: `arduino-cli compile --fqbn arduino:avr:mega --warnings all` produces no warnings in the sketch.
Flash 93.4 KB / 253.9 KB (37 %) · static SRAM 3 468 B / 8 192 B (42 %).
Behaviour verified in a host simulation (160/160 checks, see §14): `test\host\run_sim.cmd`.

## Required libraries

| Library | Version tested | Source | Used for |
|---|---|---|---|
| Servo  | 1.3.0 | bundled with Arduino IDE | pulse generation for the 4 continuous-rotation servos (Timer5) |
| Wire   | AVR core 1.8.8 | core | AS5600 over hardware I2C (needs `setWireTimeout`, core ≥ 1.8.3) |
| SPI    | AVR core 1.8.8 | core | microSD (via SD) |
| SD     | 1.3.0 | bundled with Arduino IDE | trajectory files |
| EEPROM | AVR core 1.8.8 | core | calibration storage |
| Keypad | 3.1.1 (Mark Stanley, Alexander Brevig) | Library Manager | 4×4 keypad |

No stepper or AS5600 library: the stepper runs on direct PUL/DIR/ENA (timer interrupt), and the AS5600 is read with plain register reads.

---

## 1. Architecture analysis

### Five feedback channels
| Joint | Actuator | Feedback | Measured quantity |
|---|---|---|---|
| J1 | Servo 1 (D10) | POT1 (A0) | pot on the same shaft → joint angle |
| J2 | Servo 2 (D11) | POT2 (A1) | 〃 |
| J3 | Servo 3 (D8) | POT3 (A2) | 〃 |
| J4 | Servo 4 (D9) | POT4 (A3) | 〃 |
| J5 | NEMA17 + TB6600 (D5–7) | AS5600 (I2C) | magnetic angle of the base axis |

All five sensors are sampled at **500 Hz**. Every sensor has its own calibration, a light EMA filter and a validity state machine: a leaky bad-sample counter declares the sensor invalid after persistent faults, and it becomes valid again only after 50 consecutive good samples. The pots are sensors only, never operator inputs.

### Teaching
Key `1` (or `record`) creates `TRAJnnn.CSV`, writes the header and **de-energises all actuators**: servos detached, TB6600 disabled. The operator then moves the arm by hand. Every `samplePeriodMs` (default 20 ms, set with `period`, stored in EEPROM) the recorder writes one CSV line with the *actual* filtered angles of all five joints. PWM values are never written. The next sample time is computed as `next += period`, so there is no drift, and each line stores its real timestamp. Key `2` writes the `#END` footer, flushes and closes the file, reads the footer back to verify it, and only then updates `LAST.TXT`.

### Playback
Key `3` opens the file named in `LAST.TXT`. It goes through five phases:
1. **VALIDATING.** The whole file is parsed once, in 3 ms slices per loop pass, so the keypad stays live. Nothing moves in this phase.
2. **MOVE_TO_START.** All five closed loops are enabled at the current pose and targeted at sample 0. Speed-limited setpoint shaping turns this into a smooth ramp.
3. **RUNNING.** Only two samples (A, B) are held in RAM. The target is linearly interpolated at loop rate. When the playback clock passes B, the next line is streamed from the card.
4. **SETTLING.** The last pose is held until all axes are at target, or for at most 3 s.
5. **DONE.** Actuators are released and the state returns to IDLE.

### Closed-loop control (common principle)
`target → shaped target → error = target − measured → controller → actuator → motion → new measurement`. Every axis runs this cycle continuously. No stored PWM or step count is ever replayed.

### How continuous-rotation servos are positioned
A continuous-rotation servo is a **speed actuator**. The pulse width relative to its individual `stopPWM` sets speed and direction. Position exists only because the coupled pot closes the loop: the controller turns position error into a speed command around `stopPWM`, and the pot measures the resulting position. Output uses `writeMicroseconds()` relative to the calibrated `stopPWM`. The console also accepts pulses in `myservo.write()` units: a value of 0..180 is converted with the library's own mapping (`write(a)` = 544 + a·(2400−544)/180 µs, so `write(90)` = 1472 µs).

Real servos are far from ideal. On the real arm, servo 3 did not move anywhere between ≈1400 and 1600 µs. In the calibration trace it needed 1686 µs (+186 µs from neutral) to lift the joint, and once moving it coasted on. Version 2 of the control layer therefore does not rely on fixed numbers. It stores a separate breakaway effort for each direction, adds effort automatically while a joint is stuck (stiction compensation), and stops driving early when the joint is already coasting towards the target (§7).

### How the AS5600 controls the stepper axis
The AS5600 angle is **unwrapped**: consecutive 12-bit readings are differenced along the shortest path, so 359° → 0° counts as +1°. This gives a continuous joint angle. The base loop compares the target with this angle and commands a **velocity** to the stepper driver: feed-forward plus proportional correction, capped by a braking curve. The step counter is only an internal quantity. It is resynchronised from the AS5600 each time the loop is enabled and continuously cross-checked against it (missed-step detection).

### SD storage
Each recording goes into its own 8.3 file `TRAJ001.CSV … TRAJ999.CSV`, and `LAST.TXT` holds the name of the newest *verified* file. Data is streamed line by line in both directions. RAM use does not depend on trajectory length.

### Module structure (and changes from the requested list)
```
RobotArm5Axis.ino        setup() + loop() only
RobotController          owns everything, state machine, safety supervisor
 ├─ PositionSensor ×4    pot → angle, filter, validation
 ├─ AS5600Encoder        I2C, zero/direction, unwrap, filter, status
 ├─ ServoController ×4   closed loop per continuous servo
 ├─ ServoCalibrator      "cal servo n": neutral, breakaway up/down, gain   (added)
 ├─ StepperController    Timer3-ISR step generator + accel profile
 ├─ BaseAxisController   AS5600 outer loop for J5             (added)
 ├─ SDManager            files, LAST.TXT, footer check, recovery
 ├─ TrajectoryRecorder   teaching → SD
 ├─ EepromTrajectory     teaching → internal EEPROM, and its playback source   (added)
 ├─ CsvFileSource        SD CSV file as playback source                       (added)
 ├─ TrajectoryPlayer     TrajectorySource → validated, interpolated targets
 ├─ KeypadController     isolates the Keypad library
 ├─ SerialConsole        diagnostics + calibration commands   (added)
 └─ CalibrationStore     EEPROM record with CRC              (added)
TrajectoryCsv            file format: parse/format/readLine  (added)
Config.h / Types.h       pins, constants, config structs
```
Reasons for the changes:
- **StepperController** was split from **BaseAxisController**. The first only knows steps, speed and acceleration. The second closes the loop in degrees with the AS5600. The same stepper driver also handles an *open-loop* test move, which is used to verify steps/rev.
- The **Player** never touches actuators. It only produces targets, and RobotController routes them into the controllers. This keeps the safety logic in one place.
- **CalibrationStore**, **SerialConsole** and **ServoCalibrator** keep persistence, the user interface and the calibration algorithm out of the control classes.

---

## 2. Hardware / pin validation

**Result: no pin conflicts. The pinout is used exactly as specified.** The checks, and the issues found that need a *software or wiring* response (not a pin change), are below.

| Check | Finding |
|---|---|
| Duplicate pins | None. D5–7 (TB6600), D8–11 (servos), D20–21, D22–29, D50–53, A0–A3 are all distinct; D12 is free. The TB6600 occupies D5–D7, so servos 1 and 2 were moved from D6/D7 to D10/D11. |
| SPI | The Mega's hardware SPI is **D50–D53**, not D11–D13 as on the Uno. D10/D11 can therefore carry servo signals without conflict. D53 is the SS pin; it is the SD CS and is kept as an OUTPUT, so SPI stays in master mode. |
| I2C | D20 = SDA, D21 = SCL (hardware TWI). ⚠ Mega 2560 boards normally carry **pull-ups to 5 V** on D20/D21 (check your board or clone). If the AS5600 module is powered from 3.3 V, the bus is pulled above its supply. **Power the AS5600 module from 5 V** (the chip supports 5 V operation; many modules have a 3V3/5V jumper) or use a level shifter. |
| AS5600 DIR pin | ⚠ It must be tied to GND or VCC. If it floats, the counting direction is random. Direction is set in firmware (`cal enc dir`). |
| Servo library timers | On the Mega, 1–12 servos use **Timer5** only. PWM (`analogWrite`) on D44/45/46 becomes unavailable; those pins are unused. The servo pins D10, D11, D8, D9 are driven by software in the ISR, so any digital pin works. |
| **Timer / vector conflict** | ⚠ Real software conflict: Servo.cpp on the Mega defines `TIMER1_COMPA_vect`, `TIMER3_COMPA_vect`, `TIMER4_COMPA_vect` and `TIMER5_COMPA_vect`, so a step generator cannot use any compare-A vector. **Resolution:** Timer3 runs in CTC mode 12 (TOP = ICR3) and uses **`TIMER3_CAPT_vect`**, which Servo does not define. Side effect: no `analogWrite` on D2/D3/D5. D5 is Timer3's OC3A pin, but the COM3A bits stay 0, so it works as a plain output for PUL. |
| **Library name conflict** | ⚠ Keypad's `Key.h` declares a global enumerator `IDLE` (plus macros `OPEN`, `CLOSED`, `NO_KEY`). A plain `enum SystemState { IDLE, … }` would not compile next to it. **Resolution:** `enum class SystemState`, and `Keypad.h` is included only in `KeypadController.cpp`. |
| Keypad | D22–D29 are plain GPIO. The library pulses rows and reads columns with internal pull-ups. No conflicts. |
| SD | Hardware SPI via the SD library. After the 250 kHz initialisation, file transfers run at **1 MHz** (`SD_SPI_CLOCK_HZ`) instead of the library's default 4 MHz. Recording needs only ~2.3 KB/s, and the lower clock tolerates jumper wires and marginal level shifting; on the real hardware the card initialised but writes failed at 4 MHz. The microSD *module* must level-shift 3.3 V (most "5 V" modules have a regulator and a level shifter). A card that fails init is bounded by the library timeout; the firmware never retries in a loop. |
| TB6600 | Optocoupler inputs, wired **common cathode**: PUL−, DIR−, ENA− to Mega GND; PUL+ = D5, DIR+ = D6, ENA+ = D7, so a HIGH pin switches the optocoupler on. The step pulse is 5 µs (TB6600 needs ≥ 2.5 µs). DIR is changed one timer period *before* the next step (≥ 250 µs; ≥ 5 µs required). ENA on = driver **off** (motor free), so ENA+ is driven HIGH as the first instruction in `setup()` and LOW to enable. ENA must be connected: if it is left open, the driver is always energised and a stop cannot release the motor. For common-anode wiring (PUL+, DIR+, ENA+ to 5 V, minus inputs to the pins), set `STEPPER_COMMON_ANODE = true` in `Config.h`; that inverts all three levels. Microstepping (SW1–SW3) and current (SW4–SW6) are DIP switches; `cal step auto` measures the resulting steps/deg, so the microstepping setting does not have to be typed in. Maximum pulse rate is far above the firmware's 4 000 steps/s cap. |
| Port sharing | PUL (D5 = PE3) shares PORTE with Serial0, DIR/ENA (D6/D7 = PH3/PH4) share PORTH with servos 3/4 (D8/D9) and Serial2. The step ISR uses read-modify-write on these ports. All main-code writes go through `digitalWrite()`, which disables interrupts internally, and the Servo ISR cannot interrupt the step ISR, so no bit can be lost. |
| Interrupt load | The Timer5 servo ISR takes a few µs every ~2.5 ms. The step ISR takes ~5 µs per step (≤ 4 000 steps/s is capped). The two can delay each other by ≤ ~5 µs, which is negligible for servo pulses. |
| Loop stalls | An SD block write or erase can occasionally take 10–100+ ms (the simulation, with 60 ms busy spikes, measured a worst loop of ≈50 ms; typical loop rate ≈9 kHz). Printing long `status` output also blocks for its transmit time (≈87 µs/char once the 64-byte buffer is full). During a stall, step pulses continue from the ISR at the last commanded rate, with hard limits enforced *in the ISR*. Servo pulses continue from Timer5. The servo loops simply update later. Keypad latency is at most the stall length. |
| Pot range vs. "360°" servos | ⚠ Mechanical: a pot typically has ~270–300° of electrical travel, and a continuous-rotation servo *can* drive it into its end stop. Joint limits must lie inside the pot range; `limit` enforces this. The limit, stall and following-error watchdogs are the software protection. |
| Power | Servo and motor supply voltages and currents are **not specified**, and no values are assumed. Servos: separate supply rated for the stall current of all four servos, with common GND to the Mega. TB6600: 9–42 V DC per the motor/driver rating, motor current set with SW4–SW6 to at most the NEMA17's rated current. These are hardware parameters to configure. |

Optional but recommended: a 100 kΩ–1 MΩ pull-down on each pot wiper. A broken wiper then reads ~0 and is detected as "at supply rail" instead of floating.

---

## 3. Data structures

```cpp
struct PositionSensorConfig { int16_t rawMin, rawMax; float angleMin, angleMax, offset; uint8_t inverted; };
struct ServoConfig { uint16_t stopPWM, minPWM, maxPWM; uint8_t inverted; float minAngle, maxAngle,
                     deadband, kp; uint16_t effortUp, effortDown; float maxSpeed, ffGain, brakeS; };
struct EncoderConfig { uint16_t zeroOffset; uint8_t inverted; };
struct StepperConfig { uint16_t stepsPerRev; uint8_t microstepping, invertDir; float gearRatio,
                       minAngle, maxAngle, maxSpeed, accel, deadband, kp;
                       float stepsPerDegMeasured; };   // from "cal step auto"; 0 = use spr·micro·gear
struct CalibrationData { magic, version, size, flags, samplePeriodMs,
                         pot[4], servo[4], enc, stepper, crc; };   // one EEPROM record
struct TrajSample { uint32_t t; float q[5]; };                     // 24 B
enum class SystemState { IDLE, TEACHING, PLAYBACK, ERROR };
enum FaultCode { NONE, SENSOR_POT, SENSOR_ENCODER, STALL, FOLLOWING, LIMIT,
                 STEP_MISMATCH, SD_WRITE, SD_READ, TRAJ_CORRUPT, START_TIMEOUT };
```
Units: PWM in **µs** (`writeMicroseconds`, 0.5 µs resolution rather than 1° steps). Angles in degrees, time in ms.

| Class | Responsibility |
|---|---|
| `PositionSensor` | ADC → calibrated angle; EMA filter; rail/range/jump detection with hysteresis |
| `AS5600Encoder` | `readRawAngle()`, `readDegrees()`, `setZeroOffset()/getZeroOffset()`, `setDirection()/getDirection()`, `getFilteredAngle()`, `isValid()`; unwrap; STATUS (MD/ML/MH) check |
| `ServoController` | modes OFF / RELEASING / CLOSED_LOOP / RAW; P + feed-forward + breakaway per direction + stiction boost + coast-in; watchdogs |
| `ServoCalibrator` | automatic stopPWM / direction / effortUp / effortDown / ffGain identification |
| `StepperController` | `currentPosition`, `targetPosition`, `speed`, `acceleration`, `min/maxPosition`, `enabled`; ISR step generation; position and velocity modes |
| `BaseAxisController` | AS5600 closed loop, feed-forward, missed-step detection, `cal step auto` (steps/deg and direction measured with the AS5600) |
| `SDManager` | naming, `LAST.TXT`, footer verification, recovery scan, listing |
| `TrajectoryRecorder` / `TrajectoryPlayer` | streaming write / validated streaming read + interpolation |
| `RobotController` | state machine, supervisor, operator commands, status |

### Memory decisions
- Everything is statically allocated inside one global `RobotController`. The only heap user is the SD library's `File` (~30 B per open file, always closed before reuse).
- There are no `String` objects. Commands and CSV lines use fixed buffers (64 B and 96 B) with explicit length checks. Overlong lines are rejected, never truncated silently.
- Trajectories are **never** loaded. At most 2 samples (48 B) plus one line buffer are held. The SD library's 512 B block cache is the only large buffer.
- All message strings live in flash (`F()`).
- Result: 3.4 KB static and ~4.7 KB left for stack. The console command `status` reports live free RAM.

---

## 4. State machine

```
                 ┌────────── 2 / "stop": footer, flush, close, verify, LAST.TXT ──────────┐
                 │                         * : discard file                               │
                 v                                                                        │
   power-on ──> IDLE ──── 1 / "record" (SD ok, sensors valid) ───────────────────────> TEACHING
                 │ ^                                                                      │
                 │ │  trajectory finished (DONE) / # / * / "stop"                         │
   3 / "play"    │ └─────────────────────────────────────────────┐                        │
 (SD, LAST,      v                                               │                        │
  calibrated,  PLAYBACK: VALIDATING → MOVE_TO_START → RUNNING → SETTLING → DONE           │
  sensors ok)    │                                                                        │
                 │ sensor invalid · stall · following error · limit · step mismatch ·     │
                 │ SD read/write fail · corrupt file · start timeout                      │
                 v                                                                        v
               ERROR  <──────────────────────────────────────────────────────────────────┘
      (all actuators off, files closed; * or "reset" → IDLE)
```
- `#` works in **every** state. It stops all motion, closes any open file and returns to IDLE. ERROR stays latched, because a stop is not an acknowledgement.
- IDLE also hosts diagnostic motion (`goto`, `hold`, `servo n us`, `stepper n`, `cal servo n`, `cal step auto`). All of it is stopped by `#`, `*`, `release` or `stop`, and it is refused in other states.
- A sensor becoming invalid in IDLE with no active axis only prints a warning. In TEACHING, in PLAYBACK, or on an active axis it is an ERROR.

---

## 5. Teaching algorithm (pseudocode)

```
on key 1 in IDLE:
    if SD not ready: try SD re-init once (bounded); if fails → refuse, stay IDLE
    if any of 5 sensors invalid → refuse
    release all actuators (servos: stopPWM then detach; TB6600 ENA off)
    name ← first free TRAJnnn.CSV after LAST
    open name; write "#ROBOT5,1,<period>\n" and "t_ms,j1,...,j5\n" (checked)
    t_start ← now; next ← now; state ← TEACHING

every loop in TEACHING:
    if now < next: return
    if now − next ≥ period: overruns++; next ← now + period   (never fake samples)
    else: next ← next + period
    q[j] ← filtered actual angle of joint j (pots, AS5600 unwrapped)
    line ← format(t = now − t_start, q)          (fixed 96 B buffer, overflow → error)
    if write(line) ≠ len or writeError: close, delete file, ERROR(SD_WRITE)
    every 1 s: flush; check writeError
    if t ≥ 30 min: auto stop teaching
    (a sensor becoming invalid → supervisor → ERROR, file deleted)

on key 2:
    if samples < 2: delete file → IDLE
    write "#END,<samples>,<last_t>\n"; flush; close
    if any write failed: delete file → ERROR
    re-open and check footer + count          → else ERROR, LAST unchanged
    rewrite LAST.TXT and read it back         → else ERROR
    print "Teaching stopped. Trajectory saved: /TRAJnnn.CSV" → IDLE
```

## 6. Playback algorithm (pseudocode)

```
on key 3 in IDLE:
    require SD ready, LAST valid, all CAL flags set, all sensors valid
    open LAST file; phase ← VALIDATING

VALIDATING (≤ 3 ms of work per loop pass):
    read line (buffer-bounded); parse:
        line 1 must be "#ROBOT5,1,<period>"; then "t_ms,..." columns
        samples: 6 numeric fields, finite, |q| ≤ 1000, t strictly increasing, gap ≤ 2 s
        count samples outside joint limits (they will be clamped)
        "#END,n,t" must be last; n must equal sample count; ≥ 2 samples
    any violation → ERROR(TRAJ_CORRUPT / SD_READ), nothing has moved
    at EOF: rewind, A ← first sample, target ← clamp(A.q)
            enable 5 closed loops at current pose → phase MOVE_TO_START

MOVE_TO_START:
    controllers ramp to target at their maxSpeed
    when all 5 at target for 300 ms: B ← next sample; t0 ← now; phase RUNNING
    if 30 s elapsed → ERROR(START_TIMEOUT)

RUNNING (every loop):
    tp ← A0.t + (now − t0)
    while tp ≥ B.t:  A ← B; B ← stream next line   (≤ 50 per pass)
        footer → target ← A.q; phase SETTLING
        read error / corrupt → ERROR
    f ← (tp − A.t)/(B.t − A.t);  target[j] ← clamp(A.q[j] + f·(B.q[j] − A.q[j]))
    feed target[0..3] → servo loops, target[4] → base loop

SETTLING: until all at target or 3 s → DONE → release actuators → IDLE
# at any time: stop all, close file → IDLE
```

---

## 7. Closed-loop control

### Servos 1–4 (identical algorithm, individual parameters), 50 Hz = servo frame rate
```
shaped ← shaped moved toward requested by at most maxSpeed·dt        (speed limit)
vRef   ← d(shaped)/dt (filtered)                                      (reference velocity)
e      ← shaped − pot angle
v      ← joint speed over the last 100 ms (5 control cycles; pot noise ≈ ±1°/s)
tracking (|vRef| > 0.5°/s):  c ← ffGain·vRef + kp·e                    (always driven)
holding  (static target):    c ← kp·(|e| − deadband)·sign(e)
                             stop when |e| ≤ deadband, re-engage when |e| > 2·deadband (hysteresis)
dir    ← sign(c)                                   (+ = joint angle increases)
breakaway ← dir > 0 ? effortUp : effortDown        (measured separately: gravity load)
boost (stiction compensation, per direction):
    stuck  = v·dir < max(2°/s, 0.5·|e|) and |e| > 2·deadband for ≥ 200 ms
    stuck  → boost += 150 µs/s (≤ 300 µs)
    moving → boost held; decays 300 µs/s only on target or when far too fast
    on a direction change 0.8·boost is remembered and reused next time that way
coast-in: holding and the joint already runs towards the target with v·dir > 2°/s
          and |e| < v·dir·brakeS → no drive (the joint coasts in)
effort ← breakaway + boost + |c|, saturated to (maxPWM−stopPWM) or (stopPWM−minPWM)
pwmDir ← dir · (inverted ? −1 : +1)
if joint already at a limit and c points outward → effort 0
out ← slew(effort): stop/brake immediately, reverse via stop, start at breakaway+boost,
                    then accelerate ≤ 20 µs/cycle
writeMicroseconds(stopPWM + pwmDir·out)
```
**Why the breakaway, boost and coast-in terms (version 2).** The real servos showed three effects the first control law could not handle:
- a **large, asymmetric dead zone**: servo 3 lifts only at ≈ +186 µs, while lowering needs far less because the arm's weight helps;
- **stiction that varies** with position and load;
- **coasting** after the drive stops.

A single `minEffort` was wrong for one direction or the other, so the joint either never moved or overshot. The controller now:
- starts every move at the measured breakaway for that direction;
- adds boost automatically when even that is not enough, so a slightly wrong calibration is corrected online instead of ending in a stall fault;
- stops early when the joint's own momentum will carry it into the deadband.

The stall watchdog only fires once the effort is saturated (or the boost is at its maximum) and the joint still does not move.
**Why P + feed-forward + deadband, not PID.** A continuous-rotation servo is a velocity actuator, so the plant from pulse to position is already an **integrator**. P control of an integrating plant has zero steady-state error for a fixed target; an I-term would only add windup and overshoot. For a *moving* target, though, P alone must lag by v/(kp·gain) to generate the needed speed. The simulation measured this at up to 9° on a 24°/s motion. The fix is velocity **feed-forward**: `ffGain` [µs per °/s] is the inverse of the servo's speed gain, which `cal servo n` measures. P then only corrects the residual, and playback error dropped to ≈1.4° max / 0.5° RMS. The breakaway efforts compensate the servo's internal dead zone around neutral. The deadband with hysteresis applies only to a static target, where it prevents limit cycles; while tracking, feedback acts on the full error. The effort slew limit keeps accelerations moderate.

### Base / NEMA17 (AS5600), 100 Hz outer loop, 1 kHz profile, ISR pulses
```
shaped ← shaped moved toward requested by ≤ maxSpeed·dt;  ff ← d(shaped)/dt  (filtered)
e ← shaped − AS5600 unwrapped angle
hold (v = 0, motor energised) while |e| ≤ deadband and target static; leave when |e| > 2·deadband
v ← ff + sign(e)·min(kp·|e|, √(2·accel·|e|))        deg/s
clamp |v| ≤ maxSpeed; no outward motion beyond limits
stepper.setVelocity(v · stepsPerDeg)   → accel-limited ramp → Timer3 ISR steps
stepsPerDeg = stepsPerDegMeasured (from "cal step auto"), or
              stepsPerRev · microstepping · gearRatio / 360 when nothing was measured
```
The stepper's feed-forward is exact (deg/s → steps/s is known), so tracking lag is near zero. The feedback term corrects missed steps and compliance. The √(2·a·|e|) cap keeps the axis able to stop inside the remaining error, so the acceleration limit cannot cause overshoot.

### Watchdogs (all axes)
| Watchdog | Condition | Fault |
|---|---|---|
| Sensor | pot/encoder invalid while axis active or in TEACHING/PLAYBACK | SENSOR_POT / SENSOR_ENCODER |
| Stall (servos) | effort saturated (or stiction boost at its maximum), \|e\| > 3·deadband, < 1° motion in 2.5 s | STALL |
| Step mismatch (base) | \|step-count angle − AS5600 angle\| drifts > 12° | STEP_MISMATCH |
| Following | \|e\| > 30° for > 3 s | FOLLOWING |
| Limit | actual beyond limit by > 5° while active | LIMIT |

All thresholds are in `Config.h`.

---

## 8. SD file format

File `/TRAJnnn.CSV` (nnn = 001…999). ASCII, LF line endings, max 95 characters per line.
```
#ROBOT5,1,20                     ← magic, format version, sample period (ms)
t_ms,j1,j2,j3,j4,j5              ← column names
0,90.20,45.10,120.30,88.70,10.50 ← t (ms since start, uint32, strictly increasing), 5 angles (deg, 2 decimals)
20,91.00,45.40,120.80,88.90,11.10
...
#END,1234,24660                  ← sample count, last timestamp — written last; marks the file complete
```
- j1–j4: pot angles. j5: **unwrapped** base angle relative to the AS5600 zero, which can be negative.
- A file without a valid `#END` line (power loss, card pulled, failed write) is **never** played and never becomes LAST.
- `/LAST.TXT` contains one line, e.g. `TRAJ003.CSV`. The SD library has no rename, so the file is rewritten as remove → write → read back and compare. If `LAST.TXT` is missing or broken at boot, the firmware scans TRAJ999 → TRAJ001 for the newest file with a valid footer and rewrites `LAST.TXT`.
### Internal EEPROM medium (keypad **B** / `media sd|eeprom`)

Key **B** (IDLE only) toggles where **1** records and **3** plays from: the **SD card** or the Mega's **internal EEPROM** ("Arduino"). The choice is stored in EEPROM and survives power-off.

EEPROM map (4096 B): `0–479` calibration record (compile-time checked), `480–482` medium setting, `512–4095` one trajectory:
```
header 16 B : magic "TRJE", version 1, periodMs, sampleCount, CRC16(data)
sample 0    : 5 x int16, 0.1 deg
samples 1…n : 5 x int8 = change since the previous stored value, 0.25 deg per step
```
- **Encoding:** the encoder keeps its own copy of the stored (quantised) values in integer 0.05° units, so rounding errors never accumulate. The maximum error is 0.125°, well below the 1.5° servo deadband.
- **Capacity:** 712 samples at a fixed **20 Hz** = **35.6 s**. When the EEPROM is full, recording stops and saves automatically.
- **Timing:** programming one EEPROM byte takes ≈3.4 ms. Bytes go into a 64-byte queue, and one is programmed whenever the previous write has finished, so recording never waits (longest loop pass in simulation: 1.0 ms). At 20 Hz that is 100 B/s, against a maximum of ≈290 B/s.
- **Safety:** the header is invalidated when a recording starts and written only after the data has been read back and its CRC verified. An interrupted or cancelled recording therefore never looks valid (starting a new recording replaces the stored one). Before playback the whole trajectory is decoded and its CRC checked, so corrupted data is an ERROR before any motion.
- **Wear:** EEPROM cells are rated for about 100 000 writes, and unchanged bytes are skipped. That is far more recordings than a thesis project will make.

- **Free space:** the Arduino SD library does not expose free-cluster information cheaply. A full card shows up as a failed/short write. The partial file is then deleted, LAST is unchanged and the system enters ERROR(SD_WRITE). At 50 Hz a recording uses ~2.3 KB/s (≈ 8 MB/h).

---

## 9. Calibration

All calibration is done in IDLE through the serial console (115200 baud, newline). It lives in RAM until **`cal save`**, which writes one CRC-protected EEPROM record. `EEPROM.put` only rewrites changed bytes, and nothing writes EEPROM during normal operation. A `flags` bitmap records what has been calibrated. **Playback, `goto` and `hold` are refused until the relevant flags are set**, so the placeholder defaults can never drive the robot.

1. **Potentiometers (two-point, per joint).** Servos are limp in IDLE. Move joint *n* by hand to a known low angle and type `cal pot n lo <deg>`. Move it to a known high angle and type `cal pot n hi <deg>`. The firmware averages 32 ADC readings at each point and computes `rawMin/rawMax/angleMin/angleMax` and `inverted` (set when the raw value decreases as the angle increases). The raw span must be ≥ 50 counts. Each point is the mean of 64 readings over ≈30 ms, so the noise is measured too, and the result prints the resolution (counts/deg) and the noise in degrees. Below 2 counts/deg, the firmware warns that the pot hardly turned: a pot turning with the joint gives ≈3.8 counts/deg, so this means a loose coupling or a joint not moved between lo and hi. Above ±1.5°, it warns about noise and gives wiring hints. `mon raw` streams the raw counts R1…R4 while the joint is moved by hand. Fine-tune later with `cal pot n offset <deg>`. If a joint's range really ends where the pot's track ends (raw 0 or 1023), put that calibration point there. The firmware then accepts 0/1023 at that end as a position rather than a wiring fault, and `cal pot` prints a note. A broken GND/5V wire of that pot is then detected only by the stall and following-error watchdogs, so set the limit on that side a few degrees inside the calibration point. Uncalibrated pots, and pots calibrated inside their track, still treat 0/1023 as a fault.
2. **Joint limits:** `limit n <min> <max>`. For J1–J4 these must lie inside the pot's calibrated range. For J5 they must lie inside ±179° of the AS5600 zero, because a single-turn sensor is ambiguous beyond that at power-up.
3. **Servo identification, per servo.** Put the joint mid-range (at least 3° from both limits, ideally 15° or more), then run `cal servo n` (`cal servo n auto` is the same). It works the way one would test a servo by hand with `write(90)`, `write(100)` and `write(80)`, and prints every step:
   - **Neutral.** Hold the stored stop pulse (default `write(90)` = 1472 µs) for 0.8 s. If the joint creeps (> 1°/s), step the pulse by 10 µs against the creep until the creep reverses, then bisect the bracket until the joint is still. The first test, which starts from rest, is not compared with the others, and later tests need a 2°/s margin, so a joint still settling cannot send the search the wrong way. Range ±150 µs.
   - **Ramp up / ramp down.** Starting from neutral, raise the pulse 4 µs every 120 ms (≈ 33 µs/s, up to +300 µs) until the joint has moved 2° from where it started. Motion is judged from the *mean angle of each ramp step*, so pot noise cannot fake it. The breakaway effort is the pulse at which the joint had first moved 0.8° (minus one step). A short counter-pulse then brakes the joint, and the routine waits until it is really still (< 0.5° in 0.4 s, up to 4 s). Then the same is done below neutral. A joint that carries weight shows very different values here, so both are kept: `effortUp` for increasing joint angle and `effortDown` for decreasing. `inverted` follows from the direction the joint moved above neutral.
   - **Speed test.** Drive breakaway + 40 µs for 0.3 s each way (towards the middle of the range first, so travel stays small), giving `ffGain` = 40 µs / speed (capped at 2.5 µs per °/s).
   - **Safety.** It aborts when the joint comes within 3° of a limit, when nothing moves within ±300 µs, when only one side moves, or when no still pulse is found, and says which of these happened.
   - **Result**, printed like this: `Servo 3: stopPWM=1492 us (write 91.9), effortUp=196 us, effortDown=16 us, inverted=0, ffGain=1.181 us/(deg/s)`. The speed range `minPWM..maxPWM` is set to stopPWM ± max(300, largest effort + 100) µs.

   Exact values are not critical. The closed loop adds stiction boost on its own when the stored breakaway is too small (§7).

   **Manual alternative.** Probe with `servo n <p>`, where `p` is 0..180 like `myservo.write(p)` or 544..2400 µs. Then set `cal servo n stop 90`, `cal servo n up <us>`, `cal servo n down <us>` (or `effort <us>` for both), `cal servo n dir 0|1` and `cal servo n ff <x>`. The range is set with `cal servo n range <p> <p>`, and tuning with `kp`, `db`, `speed` and `brake` (coast-in time, s).
4. **AS5600.** Turn the base to its reference (zero) position and run `cal enc zero`. Turn the base in the intended positive direction: `encoder` must show an increasing angle, otherwise run `cal enc dir 1`.
5. **Stepper: `cal step auto`.** Do this after the AS5600 zero and direction are set, with at least 12° of room to the base limits. The base moves slowly (200 steps/s) until the AS5600 has seen 10° of motion (at most 4000 steps). Steps per degree are then |steps| / |Δangle|, and if steps and angle have opposite signs the step direction is reversed. Then it returns to the start. Example output: `Base: 17.852 steps/deg (= 200 spr x 1/16 x gear 2.01), step direction reversed`. This replaces guessing microstepping jumpers and belt ratios, and removes the cause of the "stepper/encoder mismatch" fault seen on the real robot. Manual alternative: `cal step spr 200` (1.8° motor), `cal step micro <1|2|4|8|16>`, `cal step gear <ratio>`, `cal step dir 0|1`. Setting any of these by hand discards the measured value. `stepper 400` still reports commanded vs AS5600 degrees as a check. Tune with `cal step speed/accel/kp/db`.
6. `cal show` to review, then **`cal save`**.

**Records from firmware 1.x.** The EEPROM record format went from v2 to v3, because a servo's single `minEffort` became `effortUp`/`effortDown`/`brakeS` and the stepper gained the measured steps/deg. A v2 record is detected at boot and converted, then saved immediately (`EEPROM calibration: converted from firmware 1.x and saved …`). Pots, limits, AS5600 zero and direction, and the stepper settings are kept. For calibrated servos, stopPWM, direction and ffGain are kept and the old minEffort becomes both efforts. The stepper flag is cleared, so run `cal step auto` once. Re-running `cal servo n` is recommended so the new up/down efforts are measured.

**Recommended order on the real robot:** `cal pot n lo/hi` (all 4) → `limit n …` → `cal enc zero` (+ `dir`) → `cal servo 1` … `cal servo 4` → `cal step auto` → `cal save` → test with `goto n <deg>` → teach (`1`/`2`) → play (`3`).

---

## 10. Safety

| Mechanism | Implementation |
|---|---|
| Boot state | ENABLE HIGH first; no servo pulses until an axis is enabled; before attach, the servo is pre-loaded with **its own** stopPWM (Servo would otherwise start at 1500 µs). |
| Joint limits | Targets clamped to limits (player, `goto`, controllers); no outward drive at a limit (servos and base); ISR step backstop at limit ± 3°; LIMIT fault at limit ± 5°. |
| Deadband | Per axis, with ×2 re-engage hysteresis. |
| Speed limits | Setpoint shaping per joint (deg/s), PWM saturation (minPWM/maxPWM), stepper max speed plus an absolute 4 000 steps/s ceiling, raw servo pulses limited to 544–2400 µs (the `Servo::write(0..180)` range). |
| Acceleration | Servo effort slew limit; stepper trapezoidal/velocity ramp; reversal always via zero speed. |
| Sensor validation | Pots: rail (≤ 2 / ≥ 1021), outside calibrated range ± 25, impossible jumps. AS5600: I2C errors (with bus timeout), impossible jumps, magnet not detected. Leaky counter → invalid; valid again after 50 samples without rail/range readings. An isolated spike (contact noise, servo supply interference) is rejected (never enters the filter) but does not restart that count, so a slightly noisy pot cannot stay FAULT forever, while a floating wiper (mostly random readings) still trips. `status` prints the reason under a FAULT joint; `pot n` shows raw min/max and the rejected readings (jump/range/rail) since the last `pot n`. |
| Motion watchdogs | Stall, following error, step/encoder mismatch (see §7). |
| SD | Missing card → teaching/playback refused (bounded re-init attempt, ≈0.4 s); after any SD I/O failure the card is marked not-ready and re-initialised automatically on the next use, so a re-inserted card works without a manual `sd`; create/write/flush failure → file deleted, ERROR; verify before LAST; corrupt, malformed or overlong lines and missing footer → rejected *before* motion, or ERROR if found during playback. |
| Critical error | `enterError()`: servos to stopPWM → detach, stepper halted + TB6600 disabled, recorder aborted (file removed), player closed, calibration aborted, ERROR latched with fault code and joint. |
| `#` stop | Checked first in every loop pass in every state. Steps: (1) servos to stopPWM and released, (2) step pulses stop immediately, (3) TB6600 disabled, (4) playback stopped, (5) any open file closed (a teaching file is discarded), (6) IDLE, or stays in ERROR if latched. Also available as `estop` / `#` on Serial. |
| Loop health | `status` reports loop rate, worst loop time and free RAM. |

⚠ **The keypad `#` is a software stop.** It relies on the firmware running. For a physical robot, add a **hardware emergency stop** that cuts the servo supply and the TB6600 supply.

---

## 11. Complete firmware

The complete, compile-checked firmware is in [`RobotArm5Axis/`](RobotArm5Axis/). Open `RobotArm5Axis.ino` in the Arduino IDE; all other files open as tabs. Board: *Arduino Mega or Mega 2560*.

| File | Content |
|---|---|
| `RobotArm5Axis.ino` | `setup()`, `loop()` |
| `Config.h`, `Types.h/.cpp` | pins, constants, structures, names |
| `CalibrationStore.*` | EEPROM |
| `PositionSensor.*`, `AS5600Encoder.*` | sensors |
| `ServoController.*`, `ServoCalibrator.*` | servo joints |
| `StepperController.*`, `BaseAxisController.*` | base joint |
| `SDManager.*`, `TrajectoryCsv.*`, `TrajectoryRecorder.*`, `TrajectoryPlayer.*`, `TrajectorySource.h`, `CsvFileSource.*`, `EepromTrajectory.*` | trajectories |
| `KeypadController.*`, `SerialConsole.*`, `RobotController.*` | UI and coordination |

---

## 12. Wiring table

| Device | Signal | Mega pin | Notes |
|---|---|---|---|
| Servo 1 / 2 / 3 / 4 | signal | D10 / D11 / D8 / D9 | V+ from **separate servo supply** (rating not specified: size for 4× stall current); servo GND ↔ Mega GND |
| POT1 / 2 / 3 / 4 | wiper | A0 / A1 / A2 / A3 | ends to Mega 5 V and GND (ratiometric to AVCC); optional 100 k–1 M wiper pull-down |
| TB6600 | PUL+ / DIR+ / ENA+ | D5 / D6 / D7 | ENA HIGH = driver off; `STEPPER_COMMON_ANODE` for the other wiring |
| TB6600 | PUL− / DIR− / ENA− | GND | common cathode |
| TB6600 | SW1–SW3 | microstepping | any of 1…32; measured by `cal step auto` |
| TB6600 | SW4–SW6 | motor current | at most the NEMA17's rated current |
| TB6600 | VCC / GND | motor supply | 9–42 V DC (**not specified**); common GND with the Mega |
| TB6600 | A+ A− B+ B− | NEMA17 coils | never connect or disconnect the motor while powered |
| AS5600 | SDA / SCL | D20 / D21 | module at 5 V (see §2); DIR pin tied to GND |
| AS5600 | VCC / GND | 5 V / GND | diametric magnet centred on the base shaft, 0.5–3 mm gap |
| microSD | CS / MOSI / MISO / SCK | D53 / D51 / D50 / D52 | module with 3.3 V regulator + level shifter; VCC 5 V |
| Keypad | R1–R4 | D22–D25 | |
| Keypad | C1–C4 | D26–D29 | |
| USB | Serial | — | 115200 baud, newline line ending |

---

## 13. Testing procedure

Leave the monitor running during tests (`mon 100`); it prints `J1:… J5:…` lines, which the Serial Plotter can also graph.

1. **Startup.** Motor supplies off, USB only. Open the Serial Monitor (115200, *Newline*). Expect the banner, EEPROM status, `SD/AS5600/POT1–4` lines, `System state: IDLE`, `Last trajectory`. `status` should show loop rate > 1 kHz and free RAM > 4 KB.
2. **Potentiometers.** `pot 1` while turning joint 1 by hand: raw changes smoothly and stays VALID. Pull the wiper wire: within ~50 ms a `WARNING: joint 1 sensor invalid` appears (use a wiper pull-down if it floats). Reconnect it: `sensor OK again`. Then calibrate each pot (§9) and check that `pot n` shows the correct angles at two other known positions. Repeat for pots 2–4.
3. **AS5600.** `encoder`: MD=1, ML=MH=0, raw changes when the base turns. Rotate one full turn by hand: the joint angle keeps growing past 360° (unwrap works). Remove the magnet: INVALID / NO MAGNET. Run `cal enc zero`, and `cal enc dir` if needed.
4. **Servo identification.** Servo supply on. `cal servo 1` with the joint mid-range. Expect a stopPWM that is usually *not* exactly 1500 µs, and for a joint that carries weight, quite different `effortUp`/`effortDown`. Verify with `servo 1 <stopPWM>`: no creep over 10 s. Repeat for servos 2–4, then `cal step auto`, then `cal save`.
5. **Closed-loop positioning per servo.** After setting limits: `goto 1 <mid>`, then targets ±30°. The joint approaches, slows down and stops inside the deadband without oscillating (`mon` shows J1 → T1). Push the joint lightly: it returns. Hold it firmly: STALL or FOLLOWING fault within ~1.5 s → ERROR. Clear with `*`. Tune `kp`/`db`/`effort` if needed.
6. **Stepper movement.** Motor supply on. `cal step auto` (if not done yet), then `stepper 400` → the report shows commanded vs AS5600 degrees; they must match in sign and magnitude. Then `goto 5 30`, `goto 5 -30`: smooth ramps and a stop within the deadband. Hold the base: STEP_MISMATCH or FOLLOWING → ERROR, TB6600 disabled (shaft free).
7. **SD card.** `sd`, then `ls`. Remove the card and run `record`: refused with "SD card not available" and the system stays IDLE, with no hang.
8. **Teaching.** Press `1`: the servos go limp, the base turns freely, and `Teaching started: /TRAJnnn.CSV` is printed. Move all joints for ~10 s. `status` shows the growing sample count.
9. **Trajectory saving.** Press `2`: `Teaching stopped. Trajectory saved: /TRAJnnn.CSV`. `ls` shows the file. Check it on a PC: the header, ~50 lines/s and the `#END,<n>,<ms>` footer. Power-cycle: `Last trajectory` shows the same file.
10. **Playback.** Press `3`: validating → moving to start → running → finished. The motion must follow the recorded path, with no stored PWM. Compare `mon` output with the CSV. Test a corrupted copy: edit a line in the file into `abc` → `Playback failed: malformed CSV line (line N)` during VALIDATING → ERROR with no motion at all.
11. **Emergency stop.** During playback press `#`: the servos stop within one frame (≤ 20 ms), the stepper stops immediately and is unpowered (shaft free), and the state is IDLE. During teaching press `#`: the recording is discarded and LAST is unchanged.
12. **Sensor failure handling.** During playback, disconnect a pot wiper (or the AS5600 SDA): within ~50 ms → `!!! ERROR: potentiometer sensor invalid (joint n)` / `AS5600 encoder invalid`, all actuators stopped, the file closed. `*` returns to IDLE once the fault is understood; teaching and playback are refused while the sensor is invalid. Pull the SD card during playback → ERROR(SD read). Pull it during teaching → ERROR(SD write), and LAST still points to the previous valid file.

---

### Configurable hardware parameters (not invented; must be set)
Servo supply voltage and current · TB6600 supply voltage and current (SW4–SW6) · NEMA17 steps/rev (`cal step spr`) · microstepping DIP switches (measured by `cal step auto`) · base gear ratio (`cal step gear`) · pot electrical travel and joint mapping (`cal pot`) · servo neutral and speed range (`cal servo`) · joint limits (`limit`) · AS5600 zero and direction (`cal enc`) · where the AS5600 is mounted (assumed: on the base joint output; if it sits on a geared motor shaft, the ±180° start-up assumption no longer holds).

---

## 14. Host simulation (verification without hardware)

`test/host/` compiles the **unmodified firmware sources** on a PC against Arduino/AVR stubs and a physical plant model, then runs the §13 procedure automatically:

```
test\host\run_sim.cmd
```
Add `-v` to echo the firmware's Serial output.

The plant model covers:
- **Servos:** 4 continuous-rotation servos with different neutral points (1472/1515/1498/1530 µs), dead zones (6–12 µs), speed gains, directions and a 40 ms velocity lag, plus mechanical end stops. Optional per servo: a **gravity load** (extra dead zone only when lifting, e.g. +170 µs), **stick-slip** (high breakaway, low effort once moving), a **slow coast-down** (time constant up to 0.5 s) and a blocked direction. Together these reproduce the real servo 3.
- **Pots:** four different raw mappings, two of them inverted, with ±1 count noise (±5 in the noise test).
- **Stepper:** the NEMA17 is moved by the firmware's own Timer3 ISR pulses, with DIR wired reversed, a 2:1 belt and optional step loss.
- **AS5600:** magnet mounted at raw 1234, direction reversed, with noise.
- **SD card:** block latency plus random 60 ms busy spikes, with injectable removal and "card full".
- **Serial:** 115200-baud blocking model.

Simulated time advances with every stub call (analogRead 112 µs, I2C ≈ 0.5 ms, SD blocks …). Timer interrupts and the physics run during that time, so loop timing effects are real.

Results (160/160 checks, firmware version 2):

| Area | Result |
|---|---|
| Pot calibration | angle error ≤ 0.33° on all four, inversion detected |
| Servo identification (`cal servo n`) | still pulse inside the real still band on all four servos, direction correct, breakaway pulses 5–8 µs outside the real dead-zone edges, ffGain within 18 %, calibration travel ≤ 20° |
| Narrow joint (50° range), stop pulse preset 28 µs off | still pulse found by bracket search, all travel inside the 3° guard |
| Loaded joint 3 (+170 µs to lift) | `effortUp` 196 / `effortDown` 16 µs → lifts at 1688 µs (real 1680), lowers at 1476 µs (real 1486); closed loop error ≤ 1.2° both ways |
| Same joint with a wrong stored effort (15 µs) | stiction boost lifts it anyway: error −2.7°, no fault |
| Stick-slip + coasting joint (the real servo 3) | brakes, waits until still, then calibrates; travel stays within 112…154° |
| Pot noise ±5 counts | no false motion: still pulse and edges correct |
| Blocked direction / no motion at all | reported as "moves only above/below …" / "no motion on POTn …" |
| `cal step auto` | 17.85 steps/deg measured (true 17.78 = 200 × 1/16 × 2:1 belt); reversed DIR wiring detected and corrected; base returns to its start |
| AS5600 | unwrapping correct over a −170…200° sweep through the raw wrap (max error 0.36°) |
| Step response (goto 135→175) | settled ≈ 1.2 s, final error ≤ 1.4° (deadband), overshoot ≤ 3.0° |
| Teaching | 501 samples in 10 s, 0 overruns, recorded vs true angle ≤ 0.65° |
| Playback vs the operator's motion | servos ≤ 1.9° max / ≤ 1.2° RMS; base ≈ 1.1° after the 1 s start transient |
| Calibration from firmware 1.x | v2 record converted and saved; pots, limits, zero and calibrated servos kept; stepper flag cleared |
| `#` stop | TB6600 disabled and servos at stopPWM 2.1 ms after the key; no drift afterwards |
| Pot wiper open during playback | ERROR (joint 2) after 50 ms, all actuators off |
| AS5600 lost / corrupt line / missing footer | ERROR; a corrupt file is rejected before any actuator is energised |
| Card pulled / card full while teaching | ERROR(SD write), LAST.TXT unchanged; re-inserted card works again automatically |
| Blocked joint / 40 % step loss | STALL / STEP_MISMATCH fault, driver disabled |
| Power loss while teaching; deleted LAST.TXT | orphan file ignored; recovery scan restores LAST.TXT |
| Keypad B → EEPROM medium | 10 s → 201 samples with the SD card removed; longest loop pass 1.0 ms; playback tracking ≤1.6° (servos) / 1.3° (base); kept over power cycle; flipped bit → CRC ERROR before motion; full at 712 samples (35.6 s) and saved; calibration record untouched |
| Pot calibrated to the end of its track | raw 1023 accepted as a position; other pots still fault on open wires |
| Pot calibrated over only 64 counts for 60° (the real POT1) | `cal pot` warns that the pot hardly turned; a later out-of-range reading is explained by `pot 1` ("raw 412 would be −60.0 deg with this calibration"); recalibrated over the real range → valid, 0.08° error |
| Pot with 8 % noise spikes (±150…300 counts) | valid within 1 s, angle error 0.05° (spikes rejected), `pot 1` counts exactly the injected spikes; a floating wiper still faults |

Issues this simulation found and fixed in the firmware:
1. Servo auto-calibration travelled up to 67° when neutral was far from 1500 µs → replaced by a secant search.
2. P-only servo control lagged 9° on moving targets → velocity feed-forward with automatically measured `ffGain`, and no deadband while tracking.
3. AS5600 needed ≈12 s to become valid after an I2C outage (the back-off persisted after the bus returned) → back-off now depends only on the last transfer.
4. After an SD failure the card was not re-initialised → it is now marked not-ready and re-initialised on the next use.
5. Recalibrating a pot briefly marked it invalid (spurious warning, and it could fault an active axis) → filter re-seeded without clearing validity.

Issues found on the real robot and reproduced in the simulation before the version 2 rewrite:
6. Servo 3 (dead zone ≈ +186 µs when lifting, coasting) failed calibration with "same direction on both sides", and in closed loop it stalled or overshot → separate up/down breakaway, ramp-based calibration with brake and rest, stiction boost, coast-in.
7. The speed estimate over 20 ms was too noisy for rest detection (±5°/s from one ADC count) → 100 ms window, and rest/motion judged by displacement.
8. The neutral search ran away when the first test started while the joint was still settling → the first test is not compared, and later tests need a 2°/s margin.
9. Wrong microstepping/belt settings caused "stepper/encoder mismatch" → `cal step auto` measures steps/deg and direction with the AS5600.

### Hardware test sketches

The stand-alone test sketches in `hardware_tests/T01…T08` are simulated the same way. Each `.ino` is compiled unchanged against the same plant model and driven by a scripted operator:

```
test\host\run_sketch_tests.cmd
```

Result: 80/80 checks, and every sketch reports the injected faults correctly.
- **T01** reported 10 PASS / 1 WARN on a healthy system, and flagged an open wiper, a missing magnet, a missing card and a missing AS5600.
- **T07** found the neutral from its STILL band: 1471 µs against a true 1472 µs. Its guard band, 15 s timeout and empty-line stop all work.
- **T08** caught an unconfigured 2:1 belt ("effective steps per joint revolution: 6400 (configured 3200)") and reversed DIR wiring. It moved exactly the commanded 800 steps, and its stopping distance was 97 steps against a theoretical 100.

**Limits of the simulation:** the plant is idealised. Gravity load, stick-slip and coasting are modelled only as simple constant terms. There is no backlash, pot non-linearity or supply sag, and servos are linear outside their dead zone. It validates logic, timing, state handling and control structure. Gains still have to be confirmed on the real arm.
