# -*- coding: utf-8 -*-
"""
dual_planner.py — path planning for moving two robots at once (collision avoidance + low-torque paths)

  1) Waypoint combinations: direct joint interpolation / paths through low-torque 'folded poses' etc. (candidates per robot x candidates)
     -> collision-check in order of smallest gravity-torque sum (+ motion penalty) and pick the first path that passes
  2) If all are blocked, search a detour with RRT-Connect in 12-axis space (both robots' joints) + shortcut smoothing
  3) If it still fails, return the blocked pose / collision location (the GUI shows red dots)
Both robots move at the same progress rate (start and arrive together in each segment).
"""
import math
import time
import numpy as np

from robot_collision import cross_check, GROUP_OF
import power_budget as PB

KGCM = 0.0980665
GROUP_LINK = {"tool": "link_6"}


class RobotCtx:
    """Information about one robot needed for planning / checking"""
    def __init__(self, name, model, cc, M, lo, hi):
        self.name, self.model, self.cc, self.M = name, model, cc, M
        self.lo, self.hi = np.asarray(lo, float), np.asarray(hi, float)
        self.torque_limit = np.full(6, 10.0)
        self.torque_check = True
        self._tuck = None

    def world_point(self, q_deg, g_m, group):
        T = self.model.all_link_transforms(np.radians(q_deg), g_m)
        link = GROUP_LINK.get(group, group)
        return (self.M @ T[link])[:3, 3] if link in T else self.M[:3, 3]

    def torques(self, q_deg, g_m):
        return np.abs(self.model.gravity_torques(np.radians(q_deg), g_m)) / KGCM

    def tuck_j23(self):
        """The 'folded pose' with the smallest gravity torque found by changing only J2/J3 (J1, J4~J6 = 90°, collision-free)"""
        if self._tuck is None:
            best = None
            for j2 in range(20, 161, 10):
                for j3 in range(10, 171, 10):
                    q = np.array([90, j2, j3, 90, 90, 90], float)
                    if self.cc.check(q, 0.0):
                        continue
                    T = self.model.fk(np.radians(q))
                    if T[2, 3] < 0.12:
                        continue
                    c = self.torques(q, 0.0)[1:3].sum()
                    if best is None or c < best[0]:
                        best = (c, j2, j3)
            self._tuck = (best[1], best[2]) if best else (90.0, 90.0)
        return self._tuck


class DualPlanner:
    def __init__(self, a, b, log=print):
        self.a, self.b = a, b          # RobotCtx
        self.log = log
        self.self_check = True
        self.cross_check = True
        self.cross_margin = 0.002
        self.step_deg = 3.0
        self.lam = 0.02                # motion penalty [kg·cm / deg]
        self.current_limit = None      # [A] supply current limit (None = not checked)

    def static_current(self, qa, ga, qb, gb):
        """Estimated current [A] when both robots hold this pose (worst case: gripper holding an object)"""
        return (PB.joint_static(self.a.torques(qa, ga)).sum() + PB.joint_static(self.b.torques(qb, gb)).sum()
                + 2 * PB.GRIP_WORST_A)

    # ------------------------------------------------------------ pose check
    def check(self, qa, ga, qb, gb):
        """None if fine, otherwise (description, world position xyz[m], which robot / pair)"""
        for r, q, g, o in ((self.a, qa, ga, None), (self.b, qb, gb, None)):
            if self.self_check:
                h = r.cc.check(q, g)
                if h:
                    g1, g2 = h[0]
                    p = r.world_point(q, g, g1)
                    if g2 != "floor":
                        p = 0.5 * (p + r.world_point(q, g, g2))
                    return ("%s self-collision %s↔%s" % (r.name, g1, g2), p)
            if r.torque_check:
                t = r.torques(q, g)
                over = [i for i in range(6) if t[i] > r.torque_limit[i]]
                if over:
                    i = over[0]
                    return ("%s torque exceeded J%d %.1f kg·cm" % (r.name, i + 1, t[i]), r.world_point(q, g, "link_%d" % (i + 1) if i else "link_1"))
        if self.cross_check:
            h = cross_check(self.a.cc, self.a.M, qa, ga, self.b.cc, self.b.M, qb, gb, self.cross_margin)
            if h:
                ga_, gb_ = h[0]
                p = 0.5 * (self.a.world_point(qa, ga, ga_) + self.b.world_point(qb, gb, gb_))
                return ("robot-to-robot collision %s(%s)↔%s(%s)" % (self.a.name, ga_, self.b.name, gb_), p)
        if self.current_limit:
            I = self.static_current(qa, ga, qb, gb)
            lim = self.current_limit * PB.STATIC_FRAC
            if I > lim:
                ta, tb = self.a.torques(qa, ga), self.b.torques(qb, gb)
                r, t, q, g = (self.a, ta, qa, ga) if ta.max() >= tb.max() else (self.b, tb, qb, gb)
                i = int(np.argmax(t))
                return ("current exceeded: holding current %.1f A > %.1f A (%s J%d torque %.1f kg·cm is large)" % (
                    I, lim, r.name, i + 1, t[i]), r.world_point(q, g, "link_%d" % (i + 1)))
        return None

    # ------------------------------------------------------------ linear (Cartesian) + joint mixed path
    def plan_mixed(self, a0, b0, a1, b1, ga, gb, lines):
        """lines = {"a": [q...] or None, "b": [q...] or None}  (dense joint path of the robot moving linearly, start excluded)
        The linear robot follows that path, the joint robot follows direct joint interpolation at the same progress rate. No avoidance, check only."""
        a0, b0, a1, b1 = [np.asarray(x, float) for x in (a0, b0, a1, b1)]
        p = self.check(a1, ga, b1, gb)
        if p:
            return dict(ok=False, msg="the goal pose itself is impossible: " + p[0], point=p[1], qa=a1, qb=b1)
        n = max(len(lines[k]) for k in ("a", "b") if lines[k] is not None)

        def sample(path, q0, q1, s):
            if path is None:
                return q0 + (q1 - q0) * s
            full = [q0] + list(path)
            x = s * (len(full) - 1)
            i = min(int(x), len(full) - 2)
            f = x - i
            return full[i] + (full[i + 1] - full[i]) * f
        pts = [(a0, b0)]
        for i in range(1, n + 1):
            s = i / n
            pts.append((sample(lines["a"], a0, a1, s), sample(lines["b"], b0, b1, s)))
        f = self.path_problem(pts, ga, gb)
        if f:
            return dict(ok=False, msg="during linear move: " + f[0], point=f[1], qa=f[2], qb=f[3])
        return dict(ok=True, path=pts, method="linear (Cartesian)", cost=self.cost(pts, ga, gb))

    def path_problem(self, pts, ga, gb, skip_first=True):
        """pts: [(qa, qb), ...] polyline. First problem point (description, position, qa, qb) or None"""
        for k in range(len(pts) - 1):
            (a0, b0), (a1, b1) = pts[k], pts[k + 1]
            n = max(1, int(math.ceil(max(np.max(np.abs(a1 - a0)), np.max(np.abs(b1 - b0))) / self.step_deg)))
            for i in range(0 if (k == 0 and not skip_first) else 1, n + 1):
                s = i / n
                qa, qb = a0 + (a1 - a0) * s, b0 + (b1 - b0) * s
                p = self.check(qa, ga, qb, gb)
                if p:
                    return (p[0], p[1], qa, qb)
        return None

    # ------------------------------------------------------------ cost
    def cost(self, pts, ga, gb):
        c = 0.0
        for k in range(len(pts) - 1):
            (a0, b0), (a1, b1) = pts[k], pts[k + 1]
            L = max(np.max(np.abs(a1 - a0)), np.max(np.abs(b1 - b0)))
            n = max(1, int(math.ceil(L / 10.0)))
            for i in range(n + 1):
                s = i / n
                w = 0.5 if i in (0, n) else 1.0
                c += w * (self.a.torques(a0 + (a1 - a0) * s, ga).sum() +
                          self.b.torques(b0 + (b1 - b0) * s, gb).sum()) * (L / n)
            c += self.lam * L * 10.0
        return c / 100.0

    # ------------------------------------------------------------ candidate waypoints
    def _vias(self, r, q0, q1):
        mid = 0.5 * (q0 + q1)
        j2, j3 = r.tuck_j23()
        tuck = mid.copy(); tuck[1], tuck[2] = j2, j3
        half = mid.copy(); half[1], half[2] = 0.5 * (mid[1] + j2), 0.5 * (mid[2] + j3)
        # tidy the wrist first in the folded pose, then move (start / goal side)
        t0 = q0.copy(); t0[1], t0[2] = j2, j3
        t1 = q1.copy(); t1[1], t1[2] = j2, j3
        out = [[], [half], [tuck], [t0, t1]]
        return [[np.clip(v, r.lo, r.hi) for v in vs] for vs in out]

    @staticmethod
    def _merge(va, vb, a0, a1, b0, b1):
        """Per-robot waypoint lists -> synchronized polyline (the shorter one is interpolated to the same number of segments)"""
        n = max(len(va), len(vb))

        def fill(v, q0, q1):
            if len(v) == n:
                return v
            if not v:
                return [q0 + (q1 - q0) * (i + 1) / (n + 1) for i in range(n)]
            return v + [v[-1]] * (n - len(v))
        va, vb = fill(va, a0, a1), fill(vb, b0, b1)
        return [(a0, b0)] + list(zip(va, vb)) + [(a1, b1)]

    # ------------------------------------------------------------ planning
    def plan(self, a0, b0, a1, b1, ga, gb, time_budget=20.0, progress=None):
        """Returns dict: ok, path=[(qa,qb)...] (start included), method, cost  /  on failure: msg, point, qa, qb"""
        a0, b0, a1, b1 = [np.asarray(x, float) for x in (a0, b0, a1, b1)]
        for q, r, nm in ((a1, self.a, "goal"), (b1, self.b, "goal")):
            pass
        p = self.check(a1, ga, b1, gb)
        if p:
            return dict(ok=False, msg="the goal pose itself is impossible: " + p[0], point=p[1], qa=a1, qb=b1)
        cands = []
        for va in self._vias(self.a, a0, a1):
            for vb in self._vias(self.b, b0, b1):
                pts = self._merge(va, vb, a0, a1, b0, b1)
                cands.append((self.cost(pts, ga, gb), pts, "via %d/%d" % (len(va), len(vb))))
        cands.sort(key=lambda c: c[0])
        first_fail = None
        for i, (c, pts, nm) in enumerate(cands):
            if progress:
                progress("checking path candidate %d/%d" % (i + 1, len(cands)))
            f = self.path_problem(pts, ga, gb)
            if f is None:
                return dict(ok=True, path=pts, method="min torque " + ("direct" if nm == "via 0/0" else nm), cost=c)
            if nm == "via 0/0":
                first_fail = f
        # RRT-Connect (12 axes)
        if progress:
            progress("searching detour path (RRT)…")
        path = self._rrt(a0, b0, a1, b1, ga, gb, time_budget, progress)
        if path is not None:
            path = self._shortcut(path, ga, gb)
            return dict(ok=True, path=path, method="detour (RRT)", cost=self.cost(path, ga, gb))
        if first_fail is None:
            first_fail = self.path_problem(cands[0][1], ga, gb) or ("no path found", self.a.M[:3, 3], a1, b1)
        return dict(ok=False, msg=first_fail[0], point=first_fail[1], qa=first_fail[2], qb=first_fail[3])

    # ------------------------------------------------------------ RRT-Connect
    def _seg_ok(self, x, y, ga, gb):
        return self.path_problem([(x[:6], x[6:]), (y[:6], y[6:])], ga, gb) is None

    def _rrt(self, a0, b0, a1, b1, ga, gb, budget, progress):
        lo = np.concatenate([self.a.lo, self.b.lo]); hi = np.concatenate([self.a.hi, self.b.hi])
        s, g = np.concatenate([a0, b0]), np.concatenate([a1, b1])
        rng = np.random.default_rng(7)
        T1, T2 = [(s, -1)], [(g, -1)]
        step = 15.0
        t0 = time.time()

        def nearest(T, x):
            d = [np.max(np.abs(n[0] - x)) for n in T]
            return int(np.argmin(d))

        def extend(T, x):
            i = nearest(T, x)
            q = T[i][0]
            d = x - q
            m = np.max(np.abs(d))
            new = x if m <= step else q + d * (step / m)
            new = np.clip(new, lo, hi)
            if self._seg_ok(q, new, ga, gb):
                T.append((new, i))
                return len(T) - 1, np.allclose(new, x)
            return None, False

        it = 0
        while time.time() - t0 < budget:
            it += 1
            x = g if rng.random() < 0.1 else rng.uniform(lo, hi)
            i, _ = extend(T1, x)
            if i is not None:
                # pull the other tree all the way to the new point
                target = T1[i][0]
                while True:
                    j, reached = extend(T2, target)
                    if j is None:
                        break
                    if reached:
                        p1, p2 = [], []
                        k = i
                        while k >= 0:
                            p1.append(T1[k][0]); k = T1[k][1]
                        k = j
                        while k >= 0:
                            p2.append(T2[k][0]); k = T2[k][1]
                        pts = p1[::-1] + p2[1:]
                        if not np.allclose(pts[0], s):
                            pts = pts[::-1]
                        return [(p[:6], p[6:]) for p in pts]
            T1, T2 = T2, T1
            if progress and it % 20 == 0:
                progress("searching detour path (RRT) %.0f s, nodes %d" % (time.time() - t0, len(T1) + len(T2)))
        return None

    def _shortcut(self, path, ga, gb, tries=60):
        rng = np.random.default_rng(3)
        P = [np.concatenate(p) for p in path]
        for _ in range(tries):
            if len(P) <= 2:
                break
            i, j = sorted(rng.choice(len(P), 2, replace=False))
            if j - i < 2:
                continue
            if self._seg_ok(P[i], P[j], ga, gb):
                P = P[:i + 1] + P[j:]
        return [(p[:6], p[6:]) for p in P]
