# MG996R x12 Calibration (two robots, one PCA9685)

| Robot | Channels |
| --- | --- |
| Claude (ASM_RobotArm6) J1–J6 | board pins 1,2,3,8,5,9 = CH0, CH1, CH2, **CH7**, CH4, **CH8** (changed 2026-12-03: J4 CH3→CH7, J6 CH5→CH8) |
| GPT (R6_MarkedGussets) J1–J6 | board pins 11–16 = CH10–CH15 |

The grippers (CH6, CH9, SG90) are not calibrated here; the control firmware uses `GRIP_MIN_US / GRIP_MAX_US` for them.

## Procedure
1. Upload `arduino/servo_calib_firmware/servo_calib_firmware.ino` (needs the Adafruit PWM Servo Driver Library; close the serial monitor).
2. `pip install -r python/requirements.txt` → `python python/servo_calib_gui.py`
3. Connect to the port and wait for "Ready".
4. On the single (scrollable) screen, for each of the 12 channels use the slider / ±1, ±10 buttons to align the horn with a protractor, then press `Save 0°`, `Save 90°`, `Save 180°`.
5. Use `Angle test` to check e.g. 45° and 135°.
6. Press **`Save calib.h straight into the controller folder`** → the CH0–CH15 table is written to `../robot_dual_gui_go/robot_dual_gui/arduino/dual_servo_controller/calib.h` → upload `dual_servo_controller.ino` again.

Values are saved automatically to `python/servo_calib_v2.json`.
The old `python/servo_calib.json` (measured with the old CH0–5 layout) is **never modified.** If no v2 file exists, it is read once and CH3→CH7, CH5→CH8 are migrated to create the v2 file (the servos were simply re-plugged, so no re-measuring is needed).

## Notes
- Power the servos from a separate supply on PCA9685 V+, with GND shared. If a servo makes a buzzing sound at the end of its travel, you have hit a mechanical limit — back off and save the inner value.
- Values are in PCA9685 ticks (50 Hz, 27 MHz oscillator). Re-measure if you change the board.
- `All OFF`, disconnecting and closing the window send the `X` command, turning off CH0–CH15.
