# -*- coding: utf-8 -*-
"""듀얼 로봇 배치·채널 설정 (base.stl 공통 베이스 위 두 로봇)

base.stl : 300 x 170 x 5 mm 판.  윗면 z = 5 mm 에 두 로봇 베이스 바닥이 붙음.
  - 구멍 8개 (Ø3.65, 중심 (-85, 0), 반지름 51.25 mm, 45° 간격) = 클로드 고정부
      클로드(ASM_RobotArm6) 베이스 바닥 구멍 4개 Ø4.5 @ 반지름 51.5 mm, 0/90/180/270°
  - 구멍 12개 (Ø3.65, 중심 (+85, 0), 반지름 48.04 mm, 30° 간격) = 지피티 고정부
      지피티(R6_MarkedGussets) 베이스 바닥 구멍 3개 Ø4.6 @ 반지름 48.38 mm, 18.06/138.06/258.06°
  각 로봇의 yaw 는 위 구멍이 판 구멍과 겹치는 값 중에서 고른다 (클로드 45° 배수, 지피티 30° 배수 - 18.06°).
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


# 0점(홈) 방향: 두 로봇 모두 판 타원의 단축 방향(+Y)을 바라봄 --------------------------------
#   클로드: 구멍 45° 간격 -> yaw 90° 로 정확히 +Y.  홈 J1 = 90°
#           URDF 는 CAD 오프셋(J3_OFF·J5_OFF 30°)을 쓰지 않고 '서보 전부 90° = 팔 곧게 직립' 으로 정의
#           (조립: 서보를 모두 90° 로 둔 채 팔을 곧게 세워 혼을 끼움)
#   지피티: 구멍 30° 간격(+18.06° 기울어짐) -> 몸체는 가장 가까운 yaw 101.94° 로만 고정 가능.
#           홈에서 J1 을 11.94° 덜 돌려(78.06°) 팔이 정확히 +Y 를 바라보게 함.
CLAUDE_YAW = 90.0
GPT_YAW = 90.0 + (GPT_HOLE_DEG % 30.0 and (30.0 - GPT_HOLE_DEG % 30.0))   # 101.94°
GPT_J1_TRIM = GPT_YAW - 90.0                                               # 11.94°

# 로봇 정의 -----------------------------------------------------------------
#  joints_ch : J1~J6 PCA9685 채널 (보드 인쇄 번호 1~16 = CH0~CH15)
#  grip_ch   : 그리퍼(SG90) 채널
#  cmd       : 펌웨어 명령 머리글자  ("C,j1..j6,g"  /  "G,j1..j6,g")
# 관절 방향 통일 (두 로봇 같은 숫자 = 같은 방향, 월드 기준):
#   J1 +  : 위에서 볼 때 반시계        J2·J3·J5 + : 팔이 앞(+Y, 바라보는 쪽)으로 숙여짐
#   J4·J6 +: 팔 끝에서 볼 때 반시계    전부 90° = 곧게 선 직립, J1 은 단축(+Y) 방향
# ChatGPT 원본 CAD 는 J2·J5 가 반대 -> URDF 축을 뒤집고 서보 매핑 dir = -1 (서보 = 180 - 관절각)
READY_SHAPE = [90.0, 135.0, 90.0, 130.0, 90.0]     # 예비 자세 J2~J6 (두 로봇 공통): 위팔 수직, 툴이 앞(+Y)으로 수평

ROBOTS = {
    "claude": dict(
        title="Claude (ASM_RobotArm6)", short="Claude", color="#d97706",
        plate=("Claude", "ASM_RobotArm6"),
        urdf=os.path.join(MODELS, "claude_asm", "robot.urdf"),
        joints_ch=[0, 1, 2, 7, 4, 8], grip_ch=6, cmd="C",          # J4=CH7, J6=CH8 (CH3·CH5 비움)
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
