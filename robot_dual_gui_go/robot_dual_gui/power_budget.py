# -*- coding: utf-8 -*-
"""
power_budget.py — servo supply current estimate (computed from a model, not measured)

  MG996R (joint):  I = idle + stall current x (gravity torque / stall torque) + no-load running current x (speed / max speed)
  SG90 (gripper):  I = idle + running current x (speed / max speed) + (holding current if closed, assuming it grips an object)

The values are conservative datasheet approximations at 5 V. If you measure with an ammeter on your own supply and edit the numbers below,
the GUI's current limit will follow those values.
"""
import numpy as np

# MG996R
J_IDLE_A = 0.03          # receiving a signal but standing still
J_STALL_A = 2.5          # stall current
J_STALL_KGCM = 9.4       # stall torque (4.8 V)
J_RUN_A = 0.9            # running at max speed with no load
J_RUN_DPS = 315.0        # max speed (0.19 s / 60°)

# SG90 gripper
G_IDLE_A = 0.01
G_RUN_A = 0.25
G_RUN_DPS = 500.0
G_HOLD_A = 0.40          # closed = assumed to be gripping and holding an object
G_HOLD_FROM_DEG = 15.0   # within this many degrees of the closed angle counts as 'closed'

STATIC_FRAC = 0.85       # the current of a standing pose may use at most 85% of the limit (the rest is for motion)


def joint_static(tq_kgcm):
    """Stall current of the 6 joints [A] (array)"""
    r = np.clip(np.abs(np.asarray(tq_kgcm, float)) / J_STALL_KGCM, 0.0, 1.0)
    return J_IDLE_A + J_STALL_A * r


def joint_run(v_dps):
    """Extra running current of the 6 joints [A] (array, proportional to speed)"""
    return J_RUN_A * np.clip(np.abs(np.asarray(v_dps, float)) / J_RUN_DPS, 0.0, 1.0)


def grip_static(g_deg, close_deg):
    return G_IDLE_A + (G_HOLD_A if g_deg >= close_deg - G_HOLD_FROM_DEG else 0.0)


def grip_run(v_dps):
    return G_RUN_A * min(1.0, abs(v_dps) / G_RUN_DPS)


GRIP_WORST_A = G_IDLE_A + G_HOLD_A


def solve_scale(static0, static1, run_full, limit):
    """Motion ratio s (0~1) for this tick. Current I(s) = static0 + s*(static1-static0) + s*run_full <= limit"""
    slope = (static1 - static0) + run_full
    if static0 + slope <= limit:
        return 1.0
    if slope <= 0.0:              # current decreases as it moves -> allowed
        return 1.0
    return float(np.clip((limit - static0) / slope, 0.0, 1.0))
