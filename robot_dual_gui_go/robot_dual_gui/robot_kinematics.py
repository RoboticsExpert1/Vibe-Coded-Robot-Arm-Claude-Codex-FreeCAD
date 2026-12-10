# -*- coding: utf-8 -*-
"""
robot_kinematics.py
URDF parsing, forward kinematics (FK), inverse kinematics (IK), STL loading.
External dependency: numpy only. (Can be tested standalone without the GUI: python robot_kinematics.py)
"""
import math
import os
import struct
import xml.etree.ElementTree as ET

import numpy as np


# ---------------------------------------------------------------------------
# Basic transform utilities
# ---------------------------------------------------------------------------
def rot_axis(axis, angle):
    """3x3 matrix rotating by angle[rad] about the unit axis (Rodrigues)."""
    a = np.asarray(axis, dtype=float)
    n = np.linalg.norm(a)
    if n < 1e-12:
        return np.eye(3)
    x, y, z = a / n
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])


def rpy_to_matrix(roll, pitch, yaw):
    """URDF convention, fixed-axis XYZ: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def matrix_to_rpy(R):
    """3x3 -> (roll, pitch, yaw) [rad]."""
    sp = -R[2, 0]
    cp = math.hypot(R[0, 0], R[1, 0])
    pitch = math.atan2(sp, cp)
    if cp > 1e-6:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:  # gimbal lock: fix yaw = 0
        roll = math.atan2(-R[1, 2], R[1, 1])
        yaw = 0.0
    return roll, pitch, yaw


def make_T(R=None, p=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if p is not None:
        T[:3, 3] = p
    return T


def rotvec_from_matrix(R):
    """Rotation matrix -> rotation vector (axis*angle)."""
    cos_a = max(-1.0, min(1.0, (np.trace(R) - 1.0) * 0.5))
    ang = math.acos(cos_a)
    if ang < 1e-9:
        return np.zeros(3)
    if math.pi - ang < 1e-4:
        # near 180°: estimate the axis from the diagonal terms
        M = (R + np.eye(3)) * 0.5
        i = int(np.argmax(np.diag(M)))
        axis = M[:, i] / math.sqrt(max(M[i, i], 1e-12))
        return axis / np.linalg.norm(axis) * ang
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return w / (2.0 * math.sin(ang)) * ang


# ---------------------------------------------------------------------------
# URDF model
# ---------------------------------------------------------------------------
class Joint:
    def __init__(self, name, jtype, parent, child, xyz, rpy, axis,
                 lower, upper, mimic=None):
        self.name = name
        self.type = jtype
        self.parent = parent
        self.child = child
        self.T_origin = make_T(rpy_to_matrix(*rpy), xyz)
        self.axis = np.asarray(axis, dtype=float)
        n = np.linalg.norm(self.axis)
        if n > 0:
            self.axis = self.axis / n
        self.lower = lower
        self.upper = upper
        self.mimic = mimic  # (joint_name, multiplier, offset)

    def motion(self, q):
        if self.type in ("revolute", "continuous"):
            return make_T(rot_axis(self.axis, q))
        if self.type == "prismatic":
            return make_T(p=self.axis * q)
        return np.eye(4)


class Visual:
    def __init__(self, link, mesh_path, T_origin, material):
        self.link = link
        self.mesh_path = mesh_path
        self.T_origin = T_origin
        self.material = material


class RobotModel:
    """Reads a URDF tree and provides FK/IK."""

    ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
    GRIPPER_JOINT = "gripper_joint"
    TCP_LINK = "tool0"

    def __init__(self, urdf_path):
        self.urdf_path = os.path.abspath(urdf_path)
        self.base_dir = os.path.dirname(self.urdf_path)
        tree = ET.parse(self.urdf_path)
        root = tree.getroot()

        self.materials = {}
        for m in root.findall("material"):
            c = m.find("color")
            if c is not None:
                self.materials[m.get("name")] = [float(v) for v in c.get("rgba").split()]

        self.links = []
        self.visuals = []
        self.inertials = {}   # link -> (mass[kg], com xyz in link frame)
        for link in root.findall("link"):
            lname = link.get("name")
            self.links.append(lname)
            ine = link.find("inertial")
            if ine is not None and ine.find("mass") is not None:
                io = ine.find("origin")
                com = [float(v) for v in io.get("xyz", "0 0 0").split()] if io is not None else [0, 0, 0]
                self.inertials[lname] = (float(ine.find("mass").get("value")), np.array(com))
            for vis in link.findall("visual"):
                geom = vis.find("geometry")
                mesh = geom.find("mesh") if geom is not None else None
                if mesh is None:
                    continue
                org = vis.find("origin")
                xyz = [0, 0, 0]
                rpy = [0, 0, 0]
                if org is not None:
                    xyz = [float(v) for v in org.get("xyz", "0 0 0").split()]
                    rpy = [float(v) for v in org.get("rpy", "0 0 0").split()]
                mat = vis.find("material")
                color = [0.7, 0.7, 0.7, 1.0]
                if mat is not None:
                    c = mat.find("color")
                    if c is not None:
                        color = [float(v) for v in c.get("rgba").split()]
                    elif mat.get("name") in self.materials:
                        color = self.materials[mat.get("name")]
                fn = mesh.get("filename")
                if fn.startswith("package://") or fn.startswith("file://"):
                    fn = fn.split("://", 1)[1]
                    fn = os.path.join(*fn.split("/")[1:]) if not os.path.isabs(fn) else fn
                path = fn if os.path.isabs(fn) else os.path.join(self.base_dir, fn)
                self.visuals.append(Visual(lname, path, make_T(rpy_to_matrix(*rpy), xyz), color))

        self.joints = {}
        self.child_joint = {}  # child link -> joint
        for j in root.findall("joint"):
            org = j.find("origin")
            xyz = [0, 0, 0]
            rpy = [0, 0, 0]
            if org is not None:
                xyz = [float(v) for v in org.get("xyz", "0 0 0").split()]
                rpy = [float(v) for v in org.get("rpy", "0 0 0").split()]
            ax = j.find("axis")
            axis = [float(v) for v in ax.get("xyz").split()] if ax is not None else [1, 0, 0]
            lim = j.find("limit")
            lower = float(lim.get("lower", "-3.14159")) if lim is not None else -math.pi
            upper = float(lim.get("upper", "3.14159")) if lim is not None else math.pi
            mim = j.find("mimic")
            mimic = None
            if mim is not None:
                mimic = (mim.get("joint"), float(mim.get("multiplier", "1")),
                         float(mim.get("offset", "0")))
            jt = Joint(j.get("name"), j.get("type"), j.find("parent").get("link"),
                       j.find("child").get("link"), xyz, rpy, axis, lower, upper, mimic)
            self.joints[jt.name] = jt
            self.child_joint[jt.child] = jt

        children = set(self.child_joint.keys())
        roots = [l for l in self.links if l not in children]
        self.root_link = roots[0] if roots else self.links[0]

        # link order (parents first)
        order = [self.root_link]
        changed = True
        while changed:
            changed = False
            for jt in self.joints.values():
                if jt.parent in order and jt.child not in order:
                    order.append(jt.child)
                    changed = True
        self.link_order = order

        # arm chain
        self.arm = [self.joints[n] for n in self.ARM_JOINTS]
        self.lower = np.array([j.lower for j in self.arm])
        self.upper = np.array([j.upper for j in self.arm])
        # fixed transform up to tool0 (link_6 -> tool0)
        self.T_flange_tcp = np.eye(4)
        link = self.TCP_LINK
        chain = []
        while link in self.child_joint and self.child_joint[link].name not in self.ARM_JOINTS:
            chain.append(self.child_joint[link])
            link = self.child_joint[link].parent
        for jt in reversed(chain):
            self.T_flange_tcp = self.T_flange_tcp @ jt.T_origin

        # list of links hanging behind each arm joint (child side) — for the gravity torque calculation
        self.downstream = []
        for jn in self.ARM_JOINTS:
            sub = {self.joints[jn].child}
            changed = True
            while changed:
                changed = False
                for jt in self.joints.values():
                    if jt.parent in sub and jt.child not in sub:
                        sub.add(jt.child)
                        changed = True
            self.downstream.append([l for l in sub if l in self.inertials])

        g = self.joints.get(self.GRIPPER_JOINT)
        self.gripper_limits = (g.lower, g.upper) if g else (-0.005, 0.005)

    # ------------------------------------------------------------------
    def all_link_transforms(self, q_arm, gripper=0.0):
        """Dict of world transforms of all links. q_arm: 6 values [rad], gripper: [m]."""
        values = {n: float(v) for n, v in zip(self.ARM_JOINTS, q_arm)}
        values[self.GRIPPER_JOINT] = float(gripper)
        for jt in self.joints.values():
            if jt.mimic is not None:
                src, mul, off = jt.mimic
                values[jt.name] = values.get(src, 0.0) * mul + off
        T = {self.root_link: np.eye(4)}
        for link in self.link_order[1:]:
            jt = self.child_joint[link]
            T[link] = T[jt.parent] @ jt.T_origin @ jt.motion(values.get(jt.name, 0.0))
        return T

    def fk(self, q_arm):
        """tool0 world transform 4x4 (q_arm [rad])."""
        T = np.eye(4)
        for jt, q in zip(self.arm, q_arm):
            T = T @ jt.T_origin @ jt.motion(q)
        return T @ self.T_flange_tcp

    def fk_frames(self, q_arm):
        """(origin, world axis) of each joint and the TCP transform."""
        T = np.eye(4)
        origins, axes = [], []
        for jt, q in zip(self.arm, q_arm):
            T = T @ jt.T_origin
            origins.append(T[:3, 3].copy())
            axes.append(T[:3, :3] @ jt.axis)
            T = T @ jt.motion(q)
        return np.array(origins), np.array(axes), T @ self.T_flange_tcp

    def gravity_torques(self, q_arm, gripper=0.0, payload_kg=0.0, g=9.81):
        """Static gravity torque [N·m] for the 6 joints. Based on URDF masses / centers of mass (excluding acceleration and friction).
        The sign follows the URDF axis direction; use abs() for the magnitude."""
        T = self.all_link_transforms(q_arm, gripper)
        o, z, Tt = self.fk_frames(q_arm)
        gv = np.array([0.0, 0.0, -g])
        com = {l: T[l][:3, :3] @ c + T[l][:3, 3] for l, (m, c) in self.inertials.items()}
        tau = np.zeros(6)
        for j in range(6):
            f = np.zeros(3)
            for l in self.downstream[j]:
                f += np.cross(com[l] - o[j], self.inertials[l][0] * gv)
            if payload_kg:
                f += np.cross(Tt[:3, 3] - o[j], payload_kg * gv)
            tau[j] = f @ z[j]
        return tau

    def jacobian(self, q_arm):
        o, z, Tt = self.fk_frames(q_arm)
        p = Tt[:3, 3]
        J = np.zeros((6, 6))
        for i in range(6):
            J[:3, i] = np.cross(z[i], p - o[i])
            J[3:, i] = z[i]
        return J, Tt

    def ik(self, T_target, q_init, position_only=False, max_iter=150,
           tol_pos=2e-4, tol_rot=math.radians(0.3), lower=None, upper=None):
        """Damped least squares (DLS) numerical IK.
        Returns: (success, q[rad], position error[m], orientation error[rad])"""
        lo = self.lower if lower is None else lower
        hi = self.upper if upper is None else upper
        q = np.clip(np.array(q_init, dtype=float), lo, hi)
        p_t = T_target[:3, 3]
        R_t = T_target[:3, :3]
        rot_w = 0.15  # treat 1 rad of orientation error as equal to 0.15 m of position error
        best = (np.inf, q.copy(), np.inf, np.inf)
        lam = 0.02
        for _ in range(max_iter):
            J, Tc = self.jacobian(q)
            e_p = p_t - Tc[:3, 3]
            e_r = rotvec_from_matrix(R_t @ Tc[:3, :3].T)
            ep, er = np.linalg.norm(e_p), np.linalg.norm(e_r)
            cost = ep + (0.0 if position_only else rot_w * er)
            if cost < best[0]:
                best = (cost, q.copy(), ep, er)
            if ep < tol_pos and (position_only or er < tol_rot):
                return True, q, ep, er
            if position_only:
                Jr, e = J[:3], e_p
            else:
                Jr = np.vstack([J[:3], rot_w * J[3:]])
                e = np.concatenate([e_p, rot_w * e_r])
            # limit the error so a single step does not go too far
            en = np.linalg.norm(e)
            if en > 0.03:
                e = e * (0.03 / en)
            JJt = Jr @ Jr.T
            dq = Jr.T @ np.linalg.solve(JJt + (lam ** 2) * np.eye(JJt.shape[0]), e)
            m = np.max(np.abs(dq))
            if m > 0.25:
                dq *= 0.25 / m
            q = np.clip(q + dq, lo, hi)
        _, q, ep, er = best
        ok = ep < tol_pos * 3 and (position_only or er < tol_rot * 3)
        return ok, q, ep, er

    def ik_robust(self, T_target, q_init, position_only=False, tries=6, seed=None):
        """Retry with slightly perturbed initial values in case it stalls near a singularity.
        Returns the successful solution closest to q_init."""
        ok, q, ep, er = self.ik(T_target, q_init, position_only)
        if ok:
            return ok, q, ep, er
        rng = np.random.default_rng(seed)
        best = None
        for k in range(tries):
            q0 = np.array(q_init) + rng.normal(0, math.radians(8 + 4 * k), 6)
            ok2, q2, ep2, er2 = self.ik(T_target, q0, position_only)
            if ok2:
                d = np.max(np.abs(q2 - np.array(q_init)))
                if best is None or d < best[0]:
                    best = (d, q2, ep2, er2)
        if best is not None:
            return True, best[1], best[2], best[3]
        return False, q, ep, er


# ---------------------------------------------------------------------------
# STL loading (+ optional vertex-clustering simplification)
# ---------------------------------------------------------------------------
def load_stl(path):
    """STL -> (N,3,3) float32 triangle array. Supports both binary and ASCII."""
    with open(path, "rb") as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + n * 50 == len(data):
            rec = np.frombuffer(data, dtype=np.dtype([
                ("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
            return rec["v"].astype(np.float32)
    # ASCII
    verts = []
    for line in data.decode("utf-8", "ignore").splitlines():
        s = line.strip().split()
        if len(s) == 4 and s[0] == "vertex":
            verts.append([float(s[1]), float(s[2]), float(s[3])])
    return np.array(verts, dtype=np.float32).reshape(-1, 3, 3)


def simplify_triangles(tris, cell=0.001):
    """Simplify the display mesh by vertex clustering (grid cell [m])."""
    if cell <= 0 or len(tris) == 0:
        return tris
    v = tris.reshape(-1, 3)
    key = np.floor(v / cell).astype(np.int64)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    sums = np.zeros((len(uniq), 3))
    np.add.at(sums, inv, v)
    cnt = np.bincount(inv, minlength=len(uniq)).reshape(-1, 1)
    rep = (sums / cnt).astype(np.float32)
    f = inv.reshape(-1, 3)
    good = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
    f = f[good]
    # remove duplicate faces
    fs = np.sort(f, axis=1)
    _, idx = np.unique(fs, axis=0, return_index=True)
    f = f[np.sort(idx)]
    return rep[f]


# ---------------------------------------------------------------------------
if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    m = RobotModel(os.path.join(here, "robot_6r_gripper", "robot.urdf"))
    q90 = np.radians([90] * 6)
    T = m.fk(q90)
    print("TCP @ all 90deg  xyz[mm] =", np.round(T[:3, 3] * 1000, 2),
          " rpy[deg] =", np.round(np.degrees(matrix_to_rpy(T[:3, :3])), 2))
    # IK round-trip test
    rng = np.random.default_rng(0)
    ok_n = 0
    for _ in range(50):
        qt = rng.uniform(np.radians(20), np.radians(160), 6)
        Tt = m.fk(qt)
        ok, q, ep, er = m.ik(Tt, qt + rng.normal(0, 0.1, 6))
        ok_n += ok
    print("IK success rate (nearby initial values):", ok_n, "/ 50")
