# Print — 3D-printable STL files

Everything you need to print for the dual-arm setup. Units are mm. Print one set of each file unless a quantity is given.
Tested slicer target was a Bambu Lab P2S, PLA, 0.4 mm nozzle (the GPT parts were checked for that printer; Claude parts are marked `fits_P2S` in `claude/print_orientation.json`).

| Folder | What | Qty |
| --- | --- | --- |
| `base_plate/` | Shared base plate, 300 × 170 × 5 mm ellipse. 8 holes = Claude mount, 12 holes = GPT mount (Ø3.65, M4 tap) | 1 |
| `claude/` | Claude arm (ASM_RobotArm6), 9 parts. File suffix `_xN` = quantity (`P05_BearingCap688_x2` → print 2) | 1 arm |
| `gpt/` | GPT arm (R6_MarkedGussets), 10 parts: L0–L6 links + C2/C3/C5 bearing cartridges | 1 arm |
| `gpt/hardware/` | GPT printed hardware (axles, sleeves, spacers, washers), see table below | — |
| `gripper/` | Gripper printed parts (gear, holder, left/right rack) for one SG90 gripper | **2** (one per arm) |

## Print orientation
- `gpt/`: each STL is already oriented for printing (bed contact face at Z = 0, XY centered). Import the files into your slicer as **separate objects** and only move them in XY — do not rotate them. Dimensions, bed contact area and mass per part: `gpt/print_manifest.csv`.
- `claude/`: orientation per part is listed in `claude/print_orientation.json` (`orient`, `desc`).
- `gripper/`: these files are in the robot's assembly pose, **not** optimized for printing — orient them in your slicer (flat face down) as you did for the single-arm LSC gripper.

## GPT printed hardware (`gpt/hardware/`)

| File | Qty | Use |
| --- | --- | --- |
| HW01_Axle_D7.9x15 | 3 | J1 roller axle (L0), M4×6 self-tapping at both ends |
| HW02_Sleeve_D7.9x12 | 3 | J2/J3/J5 trunnion sleeve, M4×6 self-tapping at both ends |
| HW03_RollerSpacer_D10x1 | 6 | J1 roller inner-ring spacer |
| HW04_RollerWasher_D11x1 | 6 | J1 roller outer washer |
| HW05_InnerShim_D9.55x2.5 | 1 | J2 inner-ring shim |
| HW06_InnerShim_D9.55x3.0 | 2 | J3/J5 inner-ring shim |
| HW07_OutboardSpacer_D9.55x2.5 | 1 | J2 outboard inner-ring spacer |
| HW08_OutboardSpacer_D9.55x2.0 | 2 | J3/J5 outboard inner-ring spacer |
| HW09_TrunnionWasher_D10x2 | 3 | J2/J3/J5 trunnion end washer |
| `HW_ALL_PLATE_27pcs.stl` | — | all 27 small parts above, pre-arranged on one plate |

Not printed (buy): MG996R ×12, SG90 ×2, 688 bearings, M3/M4 screws, servo horns' screws.

## Notes
- The 688 bearing pockets (Ø16.20) are tight in thin PLA walls — print one cartridge and test-fit a bearing first; don't force bearings in.
- Mass estimate for the GPT arm is about 385 g of PLA at 100 % infill (actual weight depends on walls/infill).
- Not tested on real hardware — check your own print tolerances.
- Licensed for personal use only, see [LICENSE](../LICENSE).
