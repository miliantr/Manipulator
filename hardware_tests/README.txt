5-AXIS ROBOT - HARDWARE TEST SKETCHES  (Arduino Mega 2560)
===========================================================

Each folder is a separate Arduino sketch. Open the .ino in the Arduino IDE,
select board "Arduino Mega or Mega 2560", upload, open Serial Monitor at
115200 baud with line ending "Newline". Pins are identical to the main firmware.

Libraries: Servo, Wire, SPI, SD, EEPROM (bundled with the IDE)
           Keypad by Mark Stanley, Alexander Brevig (Library Manager)

Run them in this order. T01-T06 never move anything (A4988 disabled, no
servo pulses). T07-T08 move actuators - have the power switch within reach.

 T01_SystemCheck  One-shot PASS/WARN/FAIL check of pots, AS5600, SD card,
                  EEPROM and keypad. Run first after wiring. 'r' = run again.

 T02_PotTest      Live raw values of POT1..POT4, min/max/span, noise, rail
                  detection. Move each joint by hand through its full range;
                  the pot must never reach raw 0/1023 inside the joint range.
                  1..4 = fast stream for the Serial Plotter.

 T03_AS5600Test   I2C scan, raw angle, unwrapped multi-turn angle, magnet
                  status (MD/ML/MH), AGC, magnitude. Turn the base by hand.
                  Need MD=1, ML=0, MH=0. The module DIR pin must be tied to GND.

 T04_KeypadTest   Prints PRESSED/HOLD/RELEASED with row/column and ticks off
                  all 16 keys. Missing keys = open row/column wire.

 T05_SDCardTest   Card type, FAT type, size; 1000-line write/read-back verify;
                  teaching emulation (50 Hz for 10 s) with worst write latency;
                  file list incl. LAST.TXT. Only its own SDTEST.CSV is touched.
                  Card: FAT32, <= 32 GB.

 T06_EEPROMCheck  Shows whether the robot calibration record exists and which
                  calibration steps are done; hex dump; non-destructive cell
                  test on the last 16 bytes. Never changes the calibration.

 T07_ServoTest    One servo at a time, open loop, with its pot shown as speed
                  (raw/s). Find the neutral band ("STILL"); neutral = middle.
                  Checks the pot really belongs to that servo and its direction.
                  Auto-stop: 15 s without command, pot outside guard band
                  (set with "g LO HI"), "x" or empty line.

 T08_StepperTest  A4988 enable/disable, trapezoidal moves in steps or degrees,
                  speed/acceleration, DIR reversal. After every move the
                  commanded angle is compared with the AS5600 and the
                  effective steps per joint revolution is printed.
                  SET THE A4988 CURRENT LIMIT (Vref) FOR YOUR MOTOR FIRST.
                  "x" or empty line = halt + disable.

Values to write down for the main firmware calibration:
  T02: raw values at each joint's ends          -> cal pot N lo/hi, limit N
  T07: neutral pulse of each servo, direction   -> cal servo N stop / dir
  T03: raw angle at the base zero position      -> cal enc zero (done in firmware)
  T08: steps/rev, microstepping, gear, DIR      -> cal step spr/micro/gear/dir

Verified without hardware
-------------------------
All eight sketches were compiled unchanged against a simulated robot (servos
with offset neutral points, pots, NEMA17 + A4988, AS5600, SD card, keypad) and
driven by scripted tests (including the fault cases).
To re-run (e.g. after editing a sketch), from the repository root:
  test\host\run_sketch_tests.cmd
