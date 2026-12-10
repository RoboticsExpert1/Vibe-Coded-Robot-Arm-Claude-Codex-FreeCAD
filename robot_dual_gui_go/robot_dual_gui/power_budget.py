# -*- coding: utf-8 -*-
"""
power_budget.py — 서보 전원 전류 추정 (실측이 아니라 모델로 계산한 값)

  MG996R (관절):  I = 대기 + 정지 전류 x (중력 토크 / 정지 토크) + 무부하 구동 전류 x (속도 / 최고 속도)
  SG90 (그리퍼):  I = 대기 + 구동 전류 x (속도 / 최고 속도) + (닫힌 상태면 물체를 쥐고 있다고 보고 유지 전류)

값은 5 V 기준의 보수적인 데이터시트 근사입니다. 실제 전원에서 전류계로 재 보고 아래 숫자를 고치면
GUI 의 전류 제한이 그 값대로 동작합니다.
"""
import numpy as np

# MG996R
J_IDLE_A = 0.03          # 신호만 받고 가만히 있을 때
J_STALL_A = 2.5          # 정지(스톨) 전류
J_STALL_KGCM = 9.4       # 정지 토크 (4.8 V)
J_RUN_A = 0.9            # 무부하로 최고 속도로 돌 때
J_RUN_DPS = 315.0        # 최고 속도 (0.19 s / 60°)

# SG90 그리퍼
G_IDLE_A = 0.01
G_RUN_A = 0.25
G_RUN_DPS = 500.0
G_HOLD_A = 0.40          # 닫힌 상태 = 물체를 쥐고 버티는 중으로 가정
G_HOLD_FROM_DEG = 15.0   # 닫힘 각도에서 이만큼 안쪽이면 '닫힌 상태'

STATIC_FRAC = 0.85       # 가만히 있는 자세의 전류는 한도의 85% 까지만 허용 (나머지는 움직임용)


def joint_static(tq_kgcm):
    """관절 6개 정지 전류 [A] (배열)"""
    r = np.clip(np.abs(np.asarray(tq_kgcm, float)) / J_STALL_KGCM, 0.0, 1.0)
    return J_IDLE_A + J_STALL_A * r


def joint_run(v_dps):
    """관절 6개 구동 추가 전류 [A] (배열, 속도에 비례)"""
    return J_RUN_A * np.clip(np.abs(np.asarray(v_dps, float)) / J_RUN_DPS, 0.0, 1.0)


def grip_static(g_deg, close_deg):
    return G_IDLE_A + (G_HOLD_A if g_deg >= close_deg - G_HOLD_FROM_DEG else 0.0)


def grip_run(v_dps):
    return G_RUN_A * min(1.0, abs(v_dps) / G_RUN_DPS)


GRIP_WORST_A = G_IDLE_A + G_HOLD_A


def solve_scale(static0, static1, run_full, limit):
    """이번 틱 움직임 비율 s (0~1). 전류 I(s) = static0 + s*(static1-static0) + s*run_full <= limit"""
    slope = (static1 - static0) + run_full
    if static0 + slope <= limit:
        return 1.0
    if slope <= 0.0:              # 움직일수록 전류가 줄어듦 -> 허용
        return 1.0
    return float(np.clip((limit - static0) / slope, 0.0, 1.0))
