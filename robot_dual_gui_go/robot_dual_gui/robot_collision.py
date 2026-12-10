# -*- coding: utf-8 -*-
"""
robot_collision.py
URDF 충돌 메시를 구(sphere) 묶음으로 근사해서 자기충돌·바닥충돌을 검사합니다. (numpy 만 사용)

  - 메시 표면을 약 SAMPLE_M 간격으로 촘촘히 샘플링한 뒤, VOXEL_M 격자로 묶어 구로 만듭니다.
    구 반지름 = 격자 안 점들까지의 최대 거리 → 표면을 빠짐없이 덮는 보수적 근사.
  - 검사 제외 쌍(허용 충돌 행렬, ACM)은 MoveIt Setup Assistant 와 같은 방식으로 자동 생성합니다.
      1) 관절로 직접 연결된 링크 (서보가 브래킷 안에 들어가 있어 항상 맞닿음)
      2) CAD 조립 자세에서 이미 겹쳐 있는 쌍 (실제로는 충돌이 아닌 접촉)
      3) 무작위 자세 대부분에서 겹치는 쌍 (구조적으로 늘 붙어 있음)
  - 결과는 collision_cache.npz 에 저장해 두고 URDF/메시가 바뀌면 다시 만듭니다.
"""
import hashlib
import itertools
import os

import numpy as np

from robot_kinematics import load_stl

SAMPLE_M = 0.002        # 표면 샘플 간격
VOXEL_M = 0.008         # 구 묶음 격자 크기 기본값 (로봇별로 CollisionChecker(voxel=...) 로 바꿈)
CACHE_VERSION = 3
COARSE_M = 0.012        # 2단계 검사용 큰 구 격자 (캐시에는 저장 안 함, 불러올 때 계산)

# 링크 묶음: 그리퍼 부품은 link_6 과 한 몸으로 취급
GROUP_OF = {"left_finger": "tool", "right_finger": "tool", "gripper_pinion": "tool", "link_6": "tool"}

# CAD 조립(설계) 자세: R6_MarkedGussets_J2Clear 의 ServoAssembly 서보값 전부 90°
KNOWN_FREE_POSES_DEG = [[90, 90, 90, 90, 90, 90]]   # 기본값 (로봇별 known_free=...)


def _sample_surface(tris, step):
    """삼각형 표면을 약 step 간격으로 샘플링 (꼭짓점 + 면적 비례 무작위 점)."""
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
        self.margin = margin         # 추가 안전 여유 [m]
        self.voxel = voxel or VOXEL_M
        self.known_free = known_free or KNOWN_FREE_POSES_DEG
        self.floor_check = True
        self.floor_z = 0.0           # 바닥(베이스 판 밑면) 높이 [m]
        self.floor_exempt = {"base_link", "link_1"}
        self.log = log
        cache_path = cache_path or os.path.join(model.base_dir, "collision_cache.npz")
        sig = self._signature()
        if not self._load(cache_path, sig):
            log("충돌 모델 생성 중… (최초 1회, 수 초 소요)")
            self._build_spheres()
            self._build_acm()
            self._save(cache_path, sig)
        self.pairs = [p for p in itertools.combinations(self.groups, 2)
                      if frozenset(p) not in self.acm]
        log("충돌 모델: 구 %d개, 검사 쌍 %d개, 제외 쌍 %d개"
            % (sum(len(v[0]) for v in self.sph.values()), len(self.pairs), len(self.acm)))

    # ------------------------------------------------------------------ 생성
    def _signature(self):
        h = hashlib.md5(str(CACHE_VERSION).encode())
        h.update(open(self.model.urdf_path, "rb").read())
        for v in self.model.visuals:
            h.update(os.path.basename(v.mesh_path).encode())
            h.update(str(os.path.getsize(v.mesh_path)).encode())
        h.update(repr((SAMPLE_M, self.voxel, self.known_free, COARSE_M)).encode())
        return h.hexdigest()

    def _build_spheres(self):
        """링크별 구 묶음 (각 링크 자기 프레임 기준). 그리퍼 부품은 나중에 현재 자세로 변환."""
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
        # 구 개수 표시용
        self.sph = {g: (np.vstack([self.link_sph[l][0] for l in ls]),
                        np.concatenate([self.link_sph[l][1] for l in ls]))
                    for g, ls in self.group_links.items()}
        self._make_coarse()

    def _make_coarse(self):
        """R6 전용 가속: 촘촘한 구(3 mm)를 COARSE_M 격자로 묶은 큰 구. 큰 구가 겹칠 때만 촘촘한 구를 비교.
        큰 구 반지름은 안에 든 작은 구를 모두 덮으므로 결과(충돌 여부)는 촘촘한 구만 쓸 때와 같다."""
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
            # 큰 구마다 속한 작은 구 번호 (부족한 칸은 -1)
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
        # 1) 직접 연결
        for jt in self.model.joints.values():
            a, b = GROUP_OF.get(jt.parent, jt.parent), GROUP_OF.get(jt.child, jt.child)
            if a != b and a in self.groups and b in self.groups:
                acm.add(frozenset((a, b)))
        # 2) CAD 조립 자세에서 겹침
        for q in self.known_free:
            for p in self._colliding_pairs(np.radians(q), 0.0, pairs=None, margin=0.0):
                acm.add(frozenset(p))
        # 3) 무작위 자세 90% 이상에서 겹침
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
            self.log("충돌 캐시 저장 실패: %s" % e)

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

    # ------------------------------------------------------------------ 검사
    def _group_static(self):
        """그룹별로 고정된 배열(반지름, 큰 구-작은 구 인덱스 표)을 한 번만 만들어 둔다."""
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
                continue  # AABB 가 떨어져 있음
            # 1단계: 큰 구끼리 겹치는 쌍
            ii, jj = np.nonzero(((Ca[:, None, :] - Cb[None, :, :]) ** 2).sum(-1) < (Ra[:, None] + Rb[None, :] + m) ** 2)
            if len(ii) == 0:
                continue
            # 2단계: 겹친 큰 구 쌍마다 안의 작은 구끼리만 비교 (256쌍씩 묶어서)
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
        """충돌이면 [(이름, 이름), ...] (바닥은 'floor'), 없으면 []."""
        if not self.enabled:
            return []
        q = np.radians(q_deg)
        W = self._world_spheres(q, gripper_m)          # 한 번만 변환해서 링크·바닥 검사에 같이 씀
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
        """관절 선형 보간 경로를 step_deg 간격으로 검사. 반환: (충돌쌍 목록, 충돌 비율 0~1)"""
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


# ------------------------------------------------------------------ 두 로봇 사이 충돌 (듀얼 제어기)
def _to_world(W, M):
    """로봇 베이스 좌표의 구 묶음 W -> 월드 좌표 (M: 4x4 고정 변환)"""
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
    """로봇 A 와 로봇 B 의 충돌 링크 쌍 [(A그룹, B그룹), ...]. M_a, M_b: 각 로봇 베이스 -> 월드 4x4"""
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

LINK_KO = {"base_link": "베이스", "link_1": "J1링크", "link_2": "J2링크", "link_3": "J3링크",
           "link_4": "J4링크", "link_5": "J5링크", "tool": "손목/그리퍼", "floor": "바닥"}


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

