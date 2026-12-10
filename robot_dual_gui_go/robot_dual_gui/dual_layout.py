# -*- coding: utf-8 -*-
"""Dual robot placement and channel settings (two robots on the shared base.stl)

base.stl : 300 x 170 x 5 mm plate.  The bottoms of both robot bases sit on its top face at z = 5 mm.
  - 8 holes (Ø3.65, center (-85, 0), radius 51.25 mm, 45° spacing) = Claude mount
      Claude (ASM_RobotArm6) base bottom: 4 holes Ø4.5 @ radius 51.5 mm, 0/90/180/270°
  - 12 holes (Ø3.65, center (+85, 0), radius 48.04 mm, 30° spacing) = GPT mount
      GPT (R6_MarkedGussets) base bottom: 3 holes Ø4.6 @ radius 48.38 mm, 18.06/138.06/258.06°
  Each robot's yaw is chosen among the values where these holes line up with the plate holes (Claude: multiples of 45°, GPT: multiples of 30° - 18.06°).
"""
import math
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "models")
BASE_STL = os.path.join(MODELS, "base", "base.stl")
PLATE_TOP_M = 0.005
GPT_HOLE_DEG = math.degrees(math.atan2(15.0, 46.0))     # 18.06°


def mount(x_mm, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    M = np.eye(4)
    M[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    M[:3, 3] = [x_mm / 1000.0, 0.0, PLATE_TOP_M]
    return M


# Zero (home) direction: both robots face the short axis (+Y) of the plate ellipse --------------------------------
#   Claude: holes at 45° spacing -> yaw 90° points exactly along +Y.  Home J1 = 90°
#           The URDF does not use the CAD offsets (J3_OFF·J5_OFF 30°); it defines 'all servos at 90° = arm straight upright'
#           (assembly: hold all servos at 90°, stand the arm straight and fit the horns)
#   GPT: holes at 30° spacing (+18.06° tilt) -> the body can only be fixed at the nearest yaw, 101.94°.
#           At home J1 is turned 11.94° less (78.06°) so the arm points exactly along +Y.
CLAUDE_YAW = 90.0
GPT_YAW = 90.0 + (GPT_HOLE_DEG % 30.0 and (30.0 - GPT_HOLE_DEG % 30.0))   # 101.94°
GPT_J1_TRIM = GPT_YAW - 90.0                                               # 11.94°

# Robot definitions -----------------------------------------------------------------
#  joints_ch : PCA9685 channels of J1~J6 (printed board numbers 1~16 = CH0~CH15)
#  grip_ch   : gripper (SG90) channel
#  cmd       : firmware command prefix  ("C,j1..j6,g"  /  "G,j1..j6,g")
# Unified joint directions (same number = same direction for both robots, world frame):
#   J1 +  : counter-clockwise seen from above        J2·J3·J5 + : arm tilts forward (+Y, the facing side)
#   J4·J6 +: counter-clockwise seen from the arm tip    all 90° = straight upright, J1 along the short axis (+Y)
# The original ChatGPT CAD has J2·J5 reversed -> the URDF axes are flipped and the servo mapping uses dir = -1 (servo = 180 - joint angle)
READY_SHAPE = [90.0, 135.0, 90.0, 130.0, 90.0]     # ready pose J2~J6 (both robots): upper arm vertical, tool horizontal pointing forward (+Y)

ROBOTS = {
    "claude": dict(
        title="Claude (ASM_RobotArm6)", short="Claude", color="#d97706",
        plate=("Claude", "ASM_RobotArm6"),
        urdf=os.path.join(MODELS, "claude_asm", "robot.urdf"),
        joints_ch=[0, 1, 2, 7, 4, 8], grip_ch=6, cmd="C",          # J4=CH7, J6=CH8 (CH3·CH5 unused)
        hole_center_mm=-85.0, yaw_deg=CLAUDE_YAW,
        home=[90.0, 90.0, 90.0, 90.0, 90.0, 90.0],
        voxel=0.008, margin_mm=2.0,
        ready=[90.0] + READY_SHAPE),
    "gpt": dict(
        title="ChatGPT · Codex (R6_MarkedGussets)", short="ChatGPT", color="#0f9d58",
        plate=("ChatGPT", "CODEX  ·  R6_MarkedGussets"),
        urdf=os.path.join(MODELS, "gpt_r6", "robot.urdf"),
        joints_ch=[10, 11, 12, 13, 14, 15], grip_ch=9, cmd="G",
        hole_center_mm=85.0, yaw_deg=GPT_YAW,
        home=[90.0 - GPT_J1_TRIM, 90.0, 90.0, 90.0, 90.0, 90.0],
        voxel=0.003, margin_mm=0.5,
        dir=[1, -1, 1, 1, -1, 1],
        ready=[90.0 - GPT_J1_TRIM] + READY_SHAPE),
}
