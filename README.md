# 5-Axis Teaching-and-Playback Manipulator

Firmware for an educational 5-axis robot arm on an **Arduino Mega 2560**. The operator moves the arm by hand and the trajectory is recorded from the joint sensors. Playback then repeats the motion in a closed loop on all five axes.

- **J1–J4:** continuous-rotation servos on D10, D11, D8, D9 (servos 1–4), with potentiometers A0–A3 as position feedback.
- **J5 (base):** NEMA17 with a TB6600 driver (PUL+ D5, DIR+ D6, ENA+ D7; PUL-/DIR-/ENA- to GND), with an AS5600 magnetic encoder (I2C D20/D21) as position feedback.
- **Storage:** microSD card (CS D53) or the Mega's internal EEPROM, selected with keypad **B**.
- **Keypad 4×4** (rows D22–D25, columns D26–D29):

  | Key | Action |
  |---|---|
  | `1` | start teaching |
  | `2` | stop teaching |
  | `3` | play back |
  | `#` | stop |
  | `*` | cancel / acknowledge an error |
  | `B` | switch recording medium |

## Repository layout

| Path | Content |
|---|---|
| `RobotArm5Axis/` | main firmware (Arduino sketch); open `RobotArm5Axis.ino` |
| `hardware_tests/` | stand-alone bring-up sketches T01–T08 (pots, AS5600, keypad, SD, EEPROM, servos, stepper) |
| `test/host/` | PC simulation: the unmodified firmware and test sketches compiled against Arduino stubs and a physical plant model |
| `DESIGN.md` | architecture, control laws, calibration, safety, wiring, test procedure and simulation results |

## Build

Arduino IDE 2.x, board *Arduino Mega or Mega 2560*. You need these libraries:
- Servo, Wire, SPI, SD and EEPROM, which come with the IDE;
- **Keypad** by Mark Stanley and Alexander Brevig, from the Library Manager.

```
arduino-cli compile --fqbn arduino:avr:mega RobotArm5Axis
```

## Getting started

Open the Serial Monitor at 115200 baud with line ending *Newline* and type `help` for the command list.

1. `cal pot n lo <deg>` / `cal pot n hi <deg>` for each pot (move the joint by hand), then `limit n <min> <max>`.
2. `cal enc zero` (plus `cal enc dir 1` if the angle counts the wrong way).
3. `cal servo 1` … `cal servo 4`, with each joint near the middle of its range.
4. `cal step auto`.
5. `cal save`.
6. Check with `goto n <deg>`, then teach (`1` / `2`) and play back (`3`).

Details are in [DESIGN.md](DESIGN.md) §9 (calibration) and §13 (testing procedure).

## Simulation (no hardware needed)

Requires a MinGW/clang toolchain (`C:\msys64\clang64\bin`).

```
test\host\run_sim.cmd            :: firmware: 160 checks
test\host\run_sketch_tests.cmd   :: hardware test sketches: 80 checks
```
