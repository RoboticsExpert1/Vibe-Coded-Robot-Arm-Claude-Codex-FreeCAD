# -*- coding: utf-8 -*-
"""
robot_collision.py
Approximates the URDF collision meshes with groups of spheres and checks self- and floor-collisions (numpy only).

  - The mesh surface is densely sampled at about SAMPLE_M spacing, then grouped on a VOXEL_M grid into spheres.
    Sphere radius = max distance to the points in the cell → a conservative approximation that covers the surface completely.
  - Pairs excluded from checking (allowed collision matrix, ACM) are generated automatically in the same way as the MoveIt Setup Assistant.
      1) Links connected directly by a joint (the servo sits in the bracket, so they always touch)
      2) Pairs already overlapping in the CAD assembly pose (actually contact, not collision)
      3) Pairs overlapping in most random poses (structurally always touching)
  - The result is saved in collision_cache.npz and rebuilt when the URDF / meshes change.
"""
import hashlib
import itertools
import os

import numpy as np

from robot_kinematics import load_stl

SAMPLE_M = 0.002        # surface sample spacing
VOXEL_M = 0.008         # default sphere-grouping grid size (changed per robot with CollisionChecker(voxel=...))
CACHE_VERSION = 3
COARSE_M = 0.012        # large-sphere grid for the 2-stage check (not stored in the cache, computed on load)

# link groups: gripper parts are treated as one body with link_6
GROUP_OF = {"left_finger": "tool", "right_finger": "tool", "gripper_pinion": "tool", "link_6": "tool"}

# CAD assembly (design) pose: all servo values of ServoAssembly in R6_MarkedGussets_J2Clear = 90°
KNOWN_FREE_POSES_DEG = [[90, 90, 90, 90, 90, 90]]   # default (per robot known_free=...)


def _sample_surface(tris, step):
    """Sample the triangle surface at about `step` spacing (vertices + area-proportional random points)."""
    a, b, c = tris[:, 0].astype(float), tris[:, 1].astype(float), tris[:, 2].astype(float)
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    n = np.ceil(area / (step * step) * 2.0).astype(int)
    rng = np.random.default_rng(0)
    idx = np.repeat(np.arange(len(tris)), n)
    r1 = np.sqrt(rng.random(len(idx)))
    r2 = rng.random(len(idx))
    pts = (1 - r1)[:, None] * a[idx] + (r1 * (1 - r2))[:, None] * b[idx] + (r1 * r2)[:, None] * c[idx]
    return np.vstack([tris.reshape(-1, 3).astype(float), pts])


def _spheres_from_points(pts, voxel):
    key = np.floor(pts / voxel).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    k = inv.max() + 1
    cnt = np.bincount(inv, minlength=k)
    cen = np.zeros((k, 3))
    np.add.at(cen, inv, pts)
    cen /= cnt[:, None]
    d = np.linalg.norm(pts - cen[inv], axis=1)
    rad = np.zeros(k)
    np.maximum.at(rad, inv, d)
    return cen, np.maximum(rad, 0.001)


class CollisionChecker:
    def __init__(self, model, cache_path=None, log=print, voxel=None, margin=0.002, known_free=None):
        self.model = model
        self.enabled = True
        self.margin = margin         # extra safety margin [m]
        self.voxel = voxel or VOXEL_M
        self.known_free = known_free or KNOWN_FREE_POSES_DEG
        self.floor_check = True
        self.floor_z = 0.0           # floor (underside of the base plate) height [m]
        self.floor_exempt = {"base_link", "link_1"}
        self.log = log
        cache_path = cache_path or os.path.join(model.base_dir, "collision_cache.npz")
        sig = self._signature()
        if not self._load(cache_path, sig):
            log("Building collision model… (first time only, takes a few seconds)")
            self._build_spheres()
            self._build_acm()
            self._save(cache_path, sig)
        self.pairs = [p for p in itertools.combinations(self.groups, 2)
                      if frozenset(p) not in self.acm]
        log("Collision model: %d spheres, %d checked pairs, %d excluded pairs"
            % (sum(len(v[0]) for v in self.sph.values()), len(self.pairs), len(self.acm)))

    # ------------------------------------------------------------------ generation
    def _signature(self):
        h = hashlib.md5(str(CACHE_VERSION).encode())
        h.update(open(self.model.urdf_path, "rb").read())
        for v in self.model.visuals:
            h.update(os.path.basename(v.mesh_path).encode())
            h.update(str(os.path.getsize(v.mesh_path)).encode())
        h.update(repr((SAMPLE_M, self.voxel, self.known_free, COARSE_M)).encode())
        return h.hexdigest()

    def _build_spheres(self):
        """Sphere groups per link (in each link's own frame). Gripper parts are transformed to the current pose later."""
        per_link = {}
        for v in self.model.visuals:
            tris = load_stl(v.mesh_path)
            pts = _sample_surface(tris, SAMPLE_M)
            pts = pts @ v.T_origin[:3, :3].T + v.T_origin[:3, 3]
            per_link.setdefault(v.link, []).append(pts)
        self.link_sph = {}
        for link, lst in per_link.items():
            c, r = _spheres_from_points(np.vstack(lst), self.voxel)
            self.link_sph[link] = (c, r)
        self._make_groups()

    def _make_groups(self):
        self.group_links = {}
        for link in self.link_sph:
            self.group_links.setdefault(GROUP_OF.get(link, link), []).append(link)
        order = [l for l in self.model.link_order if l in self.link_sph]
        self.groups = []
        for l in order:
            g = GROUP_OF.get(l, l)
            if g not in self.groups:
                self.groups.append(g)
        # for displaying the sphere count
        self.sph = {g: (np.vstack([self.link_sph[l][0] for l in ls]),
                        np.concatenate([self.link_sph[l][1] for l in ls]))
                    for g, ls in self.group_links.items()}
        self._make_coarse()

    def _make_coarse(self):
        """R6-only speed-up: large spheres made by grouping the dense (3 mm) spheres on a COARSE_M grid. Dense spheres are compared only when the large ones overlap.
        The large-sphere radius covers all small spheres inside, so the result (collision or not) is the same as using only the dense spheres."""
        self.link_coarse = {}
        for link, (c, r) in self.link_sph.items():
            key = np.floor(c / COARSE_M).astype(np.int64)
            _, inv = np.unique(key, axis=0, return_inverse=True)
            inv = inv.reshape(-1)
            k = inv.max() + 1
            cen = np.zeros((k, 3))
            np.add.at(cen, inv, c)
            cen /= np.bincount(inv, minlength=k)[:, None]
            rad = np.zeros(k)
            np.maximum.at(rad, inv, np.linalg.norm(c - cen[inv], axis=1) + r)
            # indices of the small spheres belonging to each large sphere (-1 for unused slots)
            cnt = np.bincount(inv, minlength=k)
            pad = -np.ones((k, cnt.max()), dtype=np.int64)
            order = np.argsort(inv, kind="stable")
            start = np.concatenate([[0], np.cumsum(cnt)[:-1]])
            pos = np.arange(len(inv)) - start[inv[order]]
            pad[inv[order], pos] = order
            self.link_coarse[link] = (cen, rad, inv, pad)
        self._group_static()

    def _build_acm(self):
        acm = set()
        # 1) directly connected
        for jt in self.model.joints.values():
            a, b = GROUP_OF.get(jt.parent, jt.parent), GROUP_OF.get(jt.child, jt.child)
            if a != b and a in self.groups and b in self.groups:
                acm.add(frozenset((a, b)))
        # 2) overlapping in the CAD assembly pose
        for q in self.known_free:
            for p in self._colliding_pairs(np.radians(q), 0.0, pairs=None, margin=0.0):
                acm.add(frozenset(p))
        # 3) overlapping in 90%+ of random poses
        rng = np.random.default_rng(1)
        cnt = {}
        N = 300
        for _ in range(N):
            q = rng.uniform(self.model.lower, self.model.upper)
            for p in self._colliding_pairs(q, 0.0, pairs=None, margin=0.0):
                cnt[frozenset(p)] = cnt.get(frozenset(p), 0) + 1
        for p, c in cnt.items():
            if c >= 0.9 * N:
                acm.add(p)
        self.acm = acm

    def _save(self, path, sig):
        try:
            d = {"sig": np.array(sig), "acm": np.array([";".join(sorted(p)) for p in self.acm])}
            for l, (c, r) in self.link_sph.items():
                d["c__" + l] = c
                d["r__" + l] = r
            np.savez_compressed(path, **d)
        except Exception as e:
            self.log("Failed to save collision cache: %s" % e)

    def _load(self, path, sig):
        if not os.path.exists(path):
            return False
        try:
            d = np.load(path, allow_pickle=False)
            if str(d["sig"]) != sig:
                return False
            self.link_sph = {k[3:]: (d[k], d["r__" + k[3:]]) for k in d.files if k.startswith("c__")}
            self.acm = {frozenset(s.split(";")) for s in d["acm"].tolist()}
            self._make_groups()
            return True
        except Exception:
            return False

    # ------------------------------------------------------------------ checking
    def _group_static(self):
        """Build the per-group fixed arrays (radii, large-sphere / small-sphere index table) only once."""
        self.gstat = {}
        for g, links in self.group_links.items():
            K = max(self.link_coarse[l][3].shape[1] for l in links)
            rs, Rs, pads, fs, cs_ = [], [], [], [], []
            nf = nc = 0
            for l in links:
                c, r = self.link_sph[l]
                C, Rr, inv, pad = self.link_coarse[l]
                p = -np.ones((len(C), K), dtype=np.int64)
                p[:, :pad.shape[1]] = np.where(pad >= 0, pad + nf, -1)
                pads.append(p); rs.append(r); Rs.append(Rr)
                fs.append((l, slice(nf, nf + len(c)))); cs_.append((l, slice(nc, nc + len(C))))
                nf += len(c); nc += len(C)
            pad = np.vstack(pads)
            r = np.concatenate(rs)
            self.gstat[g] = dict(r=r, R=np.concatenate(Rs), pad=pad, valid=pad >= 0,
                                 rpad=np.where(pad >= 0, r[np.maximum(pad, 0)], -1.0),
                                 fs=fs, cs=cs_, nf=nf, nc=nc, rmax=r.max())

    def _world_spheres(self, q_rad, gripper_m):
        if not hasattr(self, "gstat"):
            self._group_static()
        T = self.model.all_link_transforms(q_rad, gripper_m)
        out = {}
        for g, st in self.gstat.items():
            c = np.empty((st["nf"], 3)); C = np.empty((st["nc"], 3))
            for (l, sf), (_, sc) in zip(st["fs"], st["cs"]):
                M = T[l]
                c[sf] = self.link_sph[l][0] @ M[:3, :3].T + M[:3, 3]
                C[sc] = self.link_coarse[l][0] @ M[:3, :3].T + M[:3, 3]
            lo, hi = c.min(0) - st["rmax"], c.max(0) + st["rmax"]
            out[g] = (c, st["r"], lo, hi, C, st["R"], st["pad"], st["rpad"])
        return out

    def _colliding_pairs(self, q_rad, gripper_m, pairs=None, margin=None, first_only=False, W=None):
        m = self.margin if margin is None else margin
        W = W if W is not None else self._world_spheres(q_rad, gripper_m)
        pairs = pairs if pairs is not None else itertools.combinations(self.groups, 2)
        hits = []
        for a, b in pairs:
            ca, ra, loa, hia, Ca, Ra, pa, rpa = W[a]
            cb, rb, lob, hib, Cb, Rb, pb, rpb = W[b]
            if np.any(loa - m > hib) or np.any(lob - m > hia):
                continue  # AABBs are apart
            # stage 1: pairs of overlapping large spheres
            ii, jj = np.nonzero(((Ca[:, None, :] - Cb[None, :, :]) ** 2).sum(-1) < (Ra[:, None] + Rb[None, :] + m) ** 2)
            if len(ii) == 0:
                continue
            # stage 2: for each overlapping large-sphere pair, compare only the small spheres inside (in batches of 256 pairs)
            hit = False
            for s in range(0, len(ii), 256):
                ia, jb = ii[s:s + 256], jj[s:s + 256]
                A, RA = ca[np.maximum(pa[ia], 0)], rpa[ia]
                B, RB = cb[np.maximum(pb[jb], 0)], rpb[jb]
                lim = RA[:, :, None] + RB[:, None, :] + m
                d2 = ((A[:, :, None, :] - B[:, None, :, :]) ** 2).sum(-1)
                if np.any((d2 < lim * lim) & (RA[:, :, None] > 0) & (RB[:, None, :] > 0)):
                    hit = True
                    break
            if hit:
                hits.append((a, b))
                if first_only:
                    return hits
        return hits

    def check(self, q_deg, gripper_m=0.0, first_only=True):
        """[(name, name), ...] if colliding (floor is 'floor'), otherwise []."""
        if not self.enabled:
            return []
        q = np.radians(q_deg)
        W = self._world_spheres(q, gripper_m)          # transformed once and shared by the link and floor checks
        hits = self._colliding_pairs(q, gripper_m, self.pairs, first_only=first_only, W=W)
        if hits and first_only:
            return hits
        if self.floor_check:
            for g, (c, r, lo, hi, *_) in W.items():
                if g in self.floor_exempt:
                    continue
                if lo[2] < self.floor_z and np.any(c[:, 2] - r < self.floor_z - 1e-4):
                    hits.append((g, "floor"))
                    if first_only:
                        return hits
        return hits

    def check_path(self, q_from, q_to, gripper_m=0.0, step_deg=2.0):
        """Check a linear joint-interpolation path at step_deg spacing. Returns: (list of colliding pairs, collision ratio 0~1)"""
        if not self.enabled:
            return [], None
        q_from = np.asarray(q_from, float)
        q_to = np.asarray(q_to, float)
        n = int(np.ceil(np.max(np.abs(q_to - q_from)) / step_deg))
        for i in range(1, n + 1):
            s = i / n
            h = self.check(q_from + (q_to - q_from) * s, gripper_m)
            if h:
                return h, s
        return [], None


# ------------------------------------------------------------------ robot-to-robot collision (dual controller)
def _to_world(W, M):
    """Sphere groups W in robot-base coordinates -> world coordinates (M: fixed 4x4 transform)"""
    R, t = M[:3, :3], M[:3, 3]
    out = {}
    for g, (c, r, lo, hi, C, Rr, pad, rpad) in W.items():
        cw = c @ R.T + t
        rm = r.max()
        out[g] = (cw, r, cw.min(0) - rm, cw.max(0) + rm, C @ R.T + t, Rr, pad, rpad)
    return out


def _pair_hit(Wa, Wb, m):
    ca, ra, loa, hia, Ca, Ra, pa, rpa = Wa
    cb, rb, lob, hib, Cb, Rb, pb, rpb = Wb
    if np.any(loa - m > hib) or np.any(lob - m > hia):
        return False
    ii, jj = np.nonzero(((Ca[:, None, :] - Cb[None, :, :]) ** 2).sum(-1) < (Ra[:, None] + Rb[None, :] + m) ** 2)
    for s in range(0, len(ii), 256):
        ia, jb = ii[s:s + 256], jj[s:s + 256]
        A, RA = ca[np.maximum(pa[ia], 0)], rpa[ia]
        B, RB = cb[np.maximum(pb[jb], 0)], rpb[jb]
        lim = RA[:, :, None] + RB[:, None, :] + m
        d2 = ((A[:, :, None, :] - B[:, None, :, :]) ** 2).sum(-1)
        if np.any((d2 < lim * lim) & (RA[:, :, None] > 0) & (RB[:, None, :] > 0)):
            return True
    return False


def cross_check(cc_a, M_a, q_a_deg, g_a, cc_b, M_b, q_b_deg, g_b, margin=0.002, first_only=True):
    """Colliding link pairs of robot A and robot B [(A group, B group), ...]. M_a, M_b: each robot base -> world 4x4"""
    Wa = _to_world(cc_a._world_spheres(np.radians(q_a_deg), g_a), M_a)
    Wb = _to_world(cc_b._world_spheres(np.radians(q_b_deg), g_b), M_b)
    hits = []
    for ga, wa in Wa.items():
        for gb, wb in Wb.items():
            if _pair_hit(wa, wb, margin):
                hits.append((ga, gb))
                if first_only:
                    return hits
    return hits

LINK_KO = {"base_link": "Base", "link_1": "J1 link", "link_2": "J2 link", "link_3": "J3 link",
           "link_4": "J4 link", "link_5": "J5 link", "tool": "Wrist/Gripper", "floor": "Floor"}


def describe(hits):
    return ", ".join("%s↔%s" % (LINK_KO.get(a, a), LINK_KO.get(b, b)) for a, b in hits)


if __name__ == "__main__":
    import time
    from robot_kinematics import RobotModel
    here = os.path.dirname(os.path.abspath(__file__))
    m = RobotModel(os.path.join(here, "robot_6r_gripper", "robot.urdf"))
    t = time.time()
    cc = CollisionChecker(m)
    print("build/load %.2fs" % (time.time() - t))
    print("ACM:", sorted(tuple(sorted(p)) for p in cc.acm))
    print("home:", cc.check([90] * 6, first_only=False))
    t = time.time()
    rng = np.random.default_rng(5)
    n_hit = 0
    for _ in range(200):
        n_hit += bool(cc.check(rng.uniform(0, 180, 6)))
    print("random 200: collide %d, %.1f ms/check" % (n_hit, (time.time() - t) / 200 * 1000))

