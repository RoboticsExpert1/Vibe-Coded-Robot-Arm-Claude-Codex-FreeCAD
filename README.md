# Dual 6-DOF Robot Arm

[![YouTube](https://img.shields.io/badge/YouTube-Watch_the_video-red?logo=youtube)](https://youtu.be/6upWeGuVgj8)

📺 **Video: https://youtu.be/6upWeGuVgj8**
🌐 [한국어 README](README.ko.md) · 📄 [License](LICENSE) ([English translation](LICENSE.en.md))

Control **two 6-DOF robot arms** (plus two grippers) with a **single PCA9685** board.
It uses the same approach as the single-arm `LSC_6-DOF_Robot_arm` project (Arduino + PCA9685 + MG996R servos, the same GUI workflow, 0°/90°/180° servo calibration), extended to two robots.

| Name | Robot (source model) | Joints J1–J6 | SG90 gripper |
| --- | --- | --- | --- |
| **Claude** | ASM_RobotArm6 (ASM_RobotArm6) | board pins **1,2,3,8,5,9** = CH0, CH1, CH2, **CH7**, CH4, **CH8** | board pin **7** = CH6 |
| **GPT** | R6_MarkedGussets | board pins **11–16** = CH10–CH15 | board pin **10** = CH9 |

Board pin numbers are the numbers printed on the PCA9685 (pin 1 = CH0). CH3 and CH5 are unused.
(2026-12-03 change: Claude J4 moved CH3→CH7 and J6 CH5→CH8. The calibration values in `calib.h` were copied to the CH7/CH8 slots, so no re-measuring is needed. However, the calibration GUI still uses the old channels (CH0–5); if you re-measure later and re-export `calib.h`, copy the CH3/CH5 values into the CH7/CH8 slots by hand.)

> ⚠️ **The robots move as soon as you connect them.** On boot (or when the USB port is opened and the Arduino resets), the firmware sets all 14 channels to **90°**, one every 0.6 s. For the first run, remove the servo horns or support the arms, and check directions and clearances. The GUI's `정지` (Stop) button only sets the target to the current position — it is **not** a power cut-off.

> 🌏 **Note:** the GUI labels and the in-code comments are in Korean. This README explains what each button/tab does.
> ⚠️ **Not tested on real hardware.** Only the on-screen simulation and path planning have been verified.

## Repository layout

```
Dual_6-DOF_Robot_arm/
├─ README.md / README.ko.md        this document (English / Korean)
├─ LICENSE / LICENSE.en.md         license (Korean original / English translation)
├─ wiring_arduino_pca9685.png      Arduino–PCA9685 wiring (only the servo channels differ, see below)
├─ robot_dual_gui_go/robot_dual_gui/
│   ├─ dual_gui.py                 ★ main control GUI
│   ├─ dual_layout.py              placement of the two robots on the base, channels, home/standby poses
│   ├─ dual_planner.py             sequence path planner (collision avoidance + low-torque paths)
│   ├─ robot_kinematics.py         URDF loader, FK, IK (same as LSC)
│   ├─ robot_collision.py          self / floor / robot-to-robot collision checks
│   ├─ power_budget.py             servo current estimate (used for the current limit)
│   ├─ requirements.txt
│   ├─ models/
│   │   ├─ base/base.stl           shared base plate (300 × 170 × 5 mm, ellipse)
│   │   ├─ claude_asm/             Claude URDF, meshes, collision cache, validation results
│   │   └─ gpt_r6/                 GPT URDF, meshes, collision cache, validation results
│   └─ arduino/dual_servo_controller/
│       ├─ dual_servo_controller.ino   ★ firmware for actual control
│       └─ calib.h                     CH0–CH15 calibration table
├─ servo_calibration_dual/
│   ├─ python/servo_calib_gui.py   ★ 12-channel calibration GUI
│   └─ arduino/servo_calib_firmware/servo_calib_firmware.ino   calibration firmware
└─ Print/                          ★ 3D-printable STL files (base plate, Claude arm, GPT arm, grippers) — see Print/README.md
```

The GUI creates `sequence.json` (sequences) and `dual_teach.json` (per-robot A/B and standby poses) in its folder.

> To **3D-print**, use the files in [`Print/`](Print/) (already oriented for printing). The STLs in `models/` are for the simulation/GUI only. The original FreeCAD sources are not included.

## 1. Parts list (changes compared to one LSC arm)

Full bill of materials: [BOM.md](BOM.md).

| Item | Qty | Note |
| --- | --- | --- |
| PCA9685 16-channel servo driver | 1 | address 0x40 |
| MG996R | 12 | J1–J6 of both robots |
| SG90 | 2 | two grippers (CH6, CH9) |
| Servo power supply | 1 set | 5 V **10 A** (the GUI's `전류 제한` current limit defaults to 9 A). Use thick wires and consider supplementary power feeds so everything doesn't go through one PCA9685 V+ terminal |
| Shared base plate `base.stl` | 1 | 8 holes = Claude mount, 12 holes = GPT mount. Hole Ø3.65 mm (for M4 tapping) |

## 2. Wiring

The Arduino–PCA9685 connection is the same as in `wiring_arduino_pca9685.png`. Only the servo plugs differ:

| Board pin | CH | Connects to |
| --- | --- | --- |
| 1, 2, 3 | CH0–CH2 | Claude J1–J3 |
| 4 | CH3 | empty |
| 5 | CH4 | Claude J5 |
| 6 | CH5 | empty |
| 7 | CH6 | Claude gripper SG90 |
| 8 | CH7 | Claude J4 |
| 9 | CH8 | Claude J6 |
| 10 | CH9 | GPT gripper SG90 |
| 11–16 | CH10–CH15 | GPT J1–J6 |

## 2-1. Assembly reference (how to fit the servo horns) — both robots: **all servos at 90° = arm standing straight up**

1. Finish calibration (section 3) first, then upload `dual_servo_controller.ino`. On power-up all 14 channels go to **90°**. (The `전체 90°` "All 90°" button in the calibration GUI does the same.)
2. With the servos powered and held at 90°, put each link in the pose below, **fit the horn** and tighten the screw. If the horn spline doesn't line up exactly, use the nearest tooth and correct the remaining error with `trim` [deg] in `dual_layout.py`.
   - **J1**: body (J2 axis direction) matches the GUI's initial-position view (for Claude, J1 = 90° points along the plate's short axis).
   - **J2 · J3**: upper arm and forearm in a **vertical straight line**.
   - **J4 · J6** (roll axes): match the GUI's initial-position view (wrist bending axis parallel to the J2/J3 axes, gripper fingers in the same direction).
   - **J5**: wrist **not bent, straight**.
3. Compare the GUI `초기 위치` (Initial position) view with the real robot side by side. This pose is the zero point (all servos at 90°).

**Joint directions (unified for both robots — the same number means the same direction)**
- J1 + : counter-clockwise seen from above / J2, J3, J5 + : the arm tilts forward (+Y, away from the nameplate) / J4, J6 + : counter-clockwise seen from the arm tip
- Standby pose (both robots): J2 90 · J3 135 · J4 90 · J5 130 · J6 90 — upper arm vertical, tool pointing forward horizontally
- The `초기 위치` (Initial position) and `예비 자세` (Standby pose) buttons move **both** robots together along a collision-free path.
- In the original ChatGPT CAD, J2 and J5 run the opposite way, so the URDF axes were flipped. The real servo uses `dir = -1`, i.e. **servo angle = 180 − joint angle** (90° stays 90°, so the assembly reference is the same). Old `sequence.json` files are converted automatically (backup saved as `.old_gpt_dir.bak`).

> The original Claude (ASM_RobotArm6) CAD has 30° offsets on J3 and J5 (`J3_OFF`, `J5_OFF` in `ArmParams`), so the arm was bent at servo 90°.
> The URDF in this package **does not use** those offsets; it is redefined with the convention above (90° = upright). J3 and J5 therefore have a range of ±90° around upright.
> A `sequence.json` saved earlier is converted on first load by adding +30° to Claude J3/J5; the original is kept as `sequence.json.old_cad_zero.bak`.

## 3. Calibration (12 channels at once)

1. Upload `servo_calibration_dual/arduino/servo_calib_firmware/servo_calib_firmware.ino`.
2. `cd servo_calibration_dual/python` → `pip install -r requirements.txt` → `python servo_calib_gui.py`
3. Connect to the port, scroll through the **Claude 1–6** and **GPT 11–16** channels, and set/save 0° / 90° / 180° for each (per-group `전체 90°` "All 90°" / `전체 OFF` "All OFF" buttons; values are saved automatically to `servo_calib.json`).
4. Press **`calib.h 를 제어기 폴더에 바로 저장`** ("save calib.h straight into the controller folder") to write the full CH0–CH15 table to `robot_dual_gui/arduino/dual_servo_controller/calib.h`. (`calib.h 내보내기` exports it elsewhere.)

The bundled `servo_calib.json` contains example values for CH0–CH5 measured on the LSC robot. **Re-measure with your own servos.**

## 4. Control firmware

Upload `dual_servo_controller.ino` (requires the Adafruit PWM Servo Driver Library).
Serial commands at 115200 baud: `C,j1..j6,g` (Claude), `G,j1..j6,g` (GPT), `H` (all 90°), `O` (PWM off), `P` (PONG).

## 5. Control GUI

```
cd robot_dual_gui_go/robot_dual_gui
pip install -r requirements.txt
python dual_gui.py
```

### Screen layout
- **Left, 3D view**: both robots on the shared base. Colliding links turn red, sequence waypoints are purple dots, blocked points are large red dots.
- **Robot selector (radio buttons)**: the `공통` (Common), `조인트` (Joints), `XYZ/RPY` and `A·B 티칭` (A/B teaching) tabs operate on the selected robot. The channel labels in the Joints tab (CH0~ / CH10~) change with it.
- **Test mode (GUI only)**: **ON by default.** While on, nothing is sent to the Arduino, so you can preview sequences and jogging on screen only. When turned off, the GUI first returns to the real robots' last pose and only then starts moving them (no sudden jumps).
- **Collision checks**: self / floor / **robot-to-robot** can each be toggled; the clearance margin is stored per robot (defaults: Claude 2 mm, GPT 0.5 mm).
- **Current limit (default 9 A)**: the current of the 14 servos is **estimated** at every moment so the limit is not exceeded (there is no current sensor — this is not a measurement).
  - Model: MG996R = idle + 2.5 A stall × (gravity torque / 9.4 kg·cm) + 0.9 A × (speed / 315 °/s); SG90 gripper = 0.25 A while moving, 0.4 A when closed (assumed to be holding an object). Edit the values at the top of `power_budget.py` (measure with an ammeter to make it accurate).
  - While moving: if the total would exceed the limit, **both robots are slowed automatically** (label shows `속도 xx%로 제한`, "speed limited to xx%"). Speed ramps up over 0.3 s at start to reduce inrush current.
  - Poses whose static holding current alone exceeds 85 % of the limit are **blocked** like collisions and shown as red dots (also applied in sequence planning).
  - Firmware: 300 °/s per-channel speed limit (protects against big jump commands); on boot, channels go to 90° **one at a time every 0.6 s** (about 8.4 s).
  - Servo positions are unknown at power-up, so the current can't be computed then; spacing the channels so only 1–2 move at a time is the protection.

### Zero point (initial position)
In the initial position both robots face the **short axis of the base ellipse (+Y)**.
- Claude: body fixed at yaw 90° → all servos at 90°.
- GPT: because of the 12-hole pattern (30° spacing) and the GPT base holes (tilted 18.06°), the body can only be fixed at yaw 101.94°. So the initial **J1 = 78.06°** to point the arm exactly along +Y. (If you re-seat the J1 servo horn, set `GPT_J1_TRIM` in `dual_layout.py` to 0.)

### Sequence mode (third tab)
1. **Two-robot jog**: buttons that move each robot independently regardless of the radio selection. At the top of `조그` (Jog) choose **joint jog (J1–J6)** or **Cartesian jog (X Y Z · Rx Ry Rz, in each robot's base frame, mm / °)**.
2. **Motion type** (per robot, applied when **moving to** that step):
   - `관절 이동` (joint move) — automatic collision-avoiding, low-torque path planning (see below).
   - `직선 이동 (카르테시안)` (Cartesian line) — the gripper tip (TCP) moves in a straight line while the orientation (RPY) changes smoothly (IK every 2.5 mm / 2°). Since the path is fixed, **no avoidance is done**; unreachable targets, singularities, collisions or over-current are shown with a red ✖ and dots.
   - Within one step, Claude can move linearly and GPT by joints (start together, arrive together).
3. Pose the robots, then press **`현재 자세 추가`** (Add current pose). Both robots' joints + grippers + motion type (+ XYZ/RPY for reference) are stored. Linear steps are listed as `직선 XYZ … RPY …`, joint steps as `관절 …`. `선택 단계 방식만 변경` changes only the motion type of the selected step. Edit with `선택 덮어쓰기` (overwrite), `삭제` (delete), `▲▼`; check with `선택 단계로 이동` (go to step).
   **Pose copy**: pick `Claude / ChatGPT / 두 로봇` (both), select steps, press `복사` (copy):
   - `선택 단계에 붙여넣기`: replaces only that robot's part in the selected steps (Ctrl/Shift for several); the other robot is unchanged.
   - `새 단계로 붙여넣기`: new step after the selected one (copied robot gets the copied pose, the other keeps the selected step's pose).
   - `로봇을 그 자세로`: moves the robot (or the on-screen model in test mode) to the copied pose — handy to tweak and then `현재 자세 추가`.
   - `단계 복제`: duplicates a whole step right after itself.
   If a pasted result hits a collision/current limit, the step is marked with a red ✖. Pasting between different robots is not supported because their joint structures differ.
4. Set **repeat count** (0 = infinite) and **wait after arrival**, then press **`▶ 시퀀스 시작`** (Start sequence). The 3D view moves too.
   Per step: both robots **start together and arrive together** → gripper action → wait. After the last step it returns to the first and repeats.

#### Automatic path planning (collision avoidance + low torque)
All step-to-step paths are planned before running (`경로 미리 검사` "pre-check" plans only).
1. It generates the direct joint move and several paths through low-gravity-torque "folded" poses, sorts them by **total torque during the move**, and uses the first one that passes collision (self / floor / robot-to-robot) and torque limits.
2. If all are blocked, it searches a detour in the 12-axis joint space of both robots with **RRT-Connect** (up to 20 s) and shortens it.
3. If still impossible, it **does not run**; the step is marked with a **red ✖ + reason** in the list and **red dots** show the collision points in 3D. `막힌 자세 보기` ("show blocked pose") displays the two robots at the blocked moment for 3 s (no commands are sent). A goal pose that is itself in collision is reported the same way.

### A·B teaching (fourth tab)
Same as the LSC controller, but it operates on the one robot selected by the radio button, and robot-to-robot collisions are checked too.

## 6. First test on real hardware
1. With test mode on, build a sequence and run it to the end on screen.
2. Connect the Arduino (robots start at 90°) → speed 5–10 % → turn test mode off.
3. In the `조인트` (Joints) tab, move each robot one axis at a time, J1 first, in small steps, and compare with the screen. If a direction is reversed, set that robot's `dir` to `-1` in `dual_layout.py`; fix assembly error with `trim` [deg].
4. `초기 위치` (Initial position) → run the sequence once at low speed.

## 7. Limitations
- Collision checking approximates meshes with spheres: a 3 mm grid for GPT and 8 mm for Claude. Do not set the clearance margin to 0.
- Torque is the **static gravity torque** computed from URDF masses (PLA 100 % infill assumed, MG996R 55 g). Acceleration, friction and held objects are not included.
- The gripper is the LSC gripper module placed virtually on each robot's tool flange; mounting-bracket compatibility has not been verified.
- Hole radius differences between the base and the robot bottoms: Claude 0.25 mm, GPT 0.34 mm (absorbed inside the Ø4.5/4.6 clearance holes).
- Path planning can take several seconds to tens of seconds when a sequence starts (identical paths are cached).
- **The real robots have not been tested.** Only the on-screen behavior and path planning were verified.

## License
Source-available, **personal use only** — not an open-source license. Redistribution, public re-uploads, and publishing videos/images made with this material require prior written permission from the author. See [LICENSE](LICENSE) (Korean, authoritative) and [LICENSE.en.md](LICENSE.en.md) (English courtesy translation). Third-party dependencies (e.g. PyQt5) keep their own licenses.

Contact / permission requests: **Lsc_robots@naver.com**

Credit: **@로봇공학자 이수철** (Robotics Engineer Sucheol Lee) · YouTube: https://youtu.be/6upWeGuVgj8
