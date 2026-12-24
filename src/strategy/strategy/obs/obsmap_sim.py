#!/usr/bin/env python3
# coding=utf-8
"""obsmap 模擬：照 HuroCup Obstacle Run 規則隨機擺場地，光線追蹤產生和 /processed_image
同格式的偽彩色畫面（320x240），讓 obsmap_core 吃一模一樣的輸入。不需要 ROS。

模擬了：
  - 步態「指令 → 實際位移」的未知比例（每局隨機 kx/ky/kθ）和漂移 → 對應「走路距離不準」
  - 走路時身體左右晃、前後點頭、上下起伏；IMU 讀值有雜訊、yaw 會慢慢飄
  - 頭部馬達刻度雜訊、頭在轉的畫面不能用
  - 色模邊緣侵蝕/膨脹、零星雜點
  - （選用）估計端相機外參誤差 --cam_err，看投影對誤差多敏感
沒模擬：真實的打光與 HSV 分割失誤、動態模糊、場外雜物 → 這些要靠實機錄的 bag。

機器人由「上帝視角」的司機開（看得到真實位置，沿 A* 路徑走），所以這裡只驗證地圖與定位，
不驗證避障策略。

用法：
  PYTHONNOUSERSITE=1 python3 obsmap_sim.py --seed 1 --out $HOME/obsmap_sim_out
  PYTHONNOUSERSITE=1 python3 obsmap_sim.py --batch 20 --no-video --out $HOME/obsmap_sim_out
"""
import argparse
import copy
import heapq
import json
import math
import os
import time
from dataclasses import dataclass

import cv2
import numpy as np

from obsmap_geom import CamParams, RayTable, camera_pose
from obsmap_core import (CLASS_BGR, GATE, HOLE, NONE, WALL, MapParams, ObsMapper)

# ---------------- 規則（kid size） ----------------
L_FINISH = 3.0      # 起點到終點線 $L
FIELD_W_RANGE = (2.0, 4.0)   # 場地寬（規則只寫 kid > 200 cm，不固定；上限 4 m 是使用者定的），每局隨機
LINE_W = 0.048      # 兩側黃色邊界線寬約 48 mm，貼在場地邊緣**外側**，不能踩（使用者 2026-12-18）
N_HOLES = (1, 3)    # 黃洞數量（不一定只有一個）
START_FREE_R = 0.25  # 規則 $C = 0.15，留大一點給機器人
S_DIAM = 0.40       # 保證通道直徑 $S
WALL_H = 0.30
WALL_T = 0.06       # 牆厚（規則沒寫，假設）
# 紅門（規則圖 Wall and Gate Obstacles）：紅板長 100~120 cm、高 50~60 cm，下緣離地約 30 cm，
# 下面兩側各放一面一般的藍牆，跟紅板**平行、排在同一條線上**（使用者 2026-12-18 更正），中間留縫。
# 縫寬：規則 OR-2.6 要讓直徑 $S 的圓能從門下過 → ≥ 40 cm。
GATE_Z = 0.30
GATE_PANEL_L = (1.00, 1.20)
GATE_PANEL_H = (0.50, 0.60)
GATE_PANEL_T = 0.02
GATE_GAP = (0.42, 0.60)   # 縫寬（≥ $S；上限假設）
P_WALL_PAIR = 0.5         # 規則場地圖的牆常兩兩接成 V/L 形

# 步態（obs.py：STAY_X=-400、STAY_Y=-100 原地踏步；x/y 單位 = 0.01 mm/步；period_t=300 ms）
STEP_T = 0.30
X0, Y0 = -400.0, -100.0
CMD_TO_M = 1e-5


@dataclass
class Box:
    cx: float
    cy: float
    yaw: float
    l: float
    t: float
    z0: float
    z1: float
    cls: int        # WALL / GATE / NONE（不上色但會擋視線）
    kind: str

    def footprint(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        hl, ht = self.l / 2, self.t / 2
        return [(self.cx + c * a - s * b, self.cy + s * a + c * b)
                for a, b in ((hl, ht), (-hl, ht), (-hl, -ht), (hl, -ht))]


def rect_poly(cx, cy, yaw, l, w):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * a - s * b, cy + s * a + c * b) for a, b in ((l / 2, w / 2), (-l / 2, w / 2), (-l / 2, -w / 2), (l / 2, -w / 2))]


class Field:
    """世界座標：原點 = 起點，x 朝終點線。場地 y 範圍 = [y_lo, y_hi]（起點不一定在中間）。"""
    RES = 0.02

    def __init__(self, rng, gate_only_path=False):
        self.rng = rng
        for _ in range(2000):
            if self._try(gate_only_path):
                return
        raise RuntimeError("場地產生失敗")

    def _try(self, gate_only_path):
        rng = self.rng
        self.W = W = rng.uniform(*FIELD_W_RANGE)
        off = rng.uniform(-0.3 * W, 0.3 * W)         # 起點相對場地中線的偏移
        self.y_lo, self.y_hi = -W / 2 - off, W / 2 - off
        boxes, holes = [], []

        def rand_xy(margin):
            return rng.uniform(0.35, L_FINISH - 0.1), rng.uniform(self.y_lo + margin, self.y_hi - margin)

        # 5 面牆：一半機率兩面接成 V/L 形（共用一個端點）
        clusters = []
        n_left = 5
        while n_left > 0:
            l = rng.uniform(0.40, 0.60)
            yaw = rng.choice([0.0, math.pi / 2]) if rng.random() < 0.5 else rng.uniform(0, math.pi)
            x, y = rand_xy(0.1)
            cl = [Box(x, y, yaw, l, WALL_T, 0.0, WALL_H, WALL, 'wall')]
            if n_left >= 2 and rng.random() < P_WALL_PAIR:
                ex, ey = x + math.cos(yaw) * l / 2, y + math.sin(yaw) * l / 2
                yaw2 = yaw + rng.choice([-1, 1]) * math.radians(rng.uniform(60, 120))
                l2 = rng.uniform(0.40, 0.60)
                cl.append(Box(ex + math.cos(yaw2) * l2 / 2, ey + math.sin(yaw2) * l2 / 2, yaw2, l2, WALL_T, 0.0, WALL_H, WALL, 'wall'))
            clusters.append(cl)
            boxes += cl
            n_left -= len(cl)
        # 1 個門：紅板架在兩面藍牆上
        pl = rng.uniform(*GATE_PANEL_L)
        ph = rng.uniform(*GATE_PANEL_H)
        gyaw = math.pi / 2 + rng.uniform(-0.3, 0.3)          # 紅板大致橫跨前進方向
        gap = rng.uniform(GATE_GAP[0], 0.60)
        gx, gy = rand_xy(max(pl / 2, gap / 2 + 0.6) + 0.05)
        gate_cl = [Box(gx, gy, gyaw, pl, GATE_PANEL_T, GATE_Z, GATE_Z + ph, GATE, 'gate')]
        c, s = math.cos(gyaw), math.sin(gyaw)
        for sgn in (-1, 1):
            lw = rng.uniform(0.40, 0.60)
            off = sgn * (gap / 2 + lw / 2)          # 牆的內緣在 ±gap/2，沿紅板方向排
            gate_cl.append(Box(gx + c * off, gy + s * off, gyaw, lw, WALL_T, 0.0, GATE_Z, WALL, 'gatewall'))
        clusters.append(gate_cl)
        boxes += gate_cl
        # 黃洞（貼地，1~3 個）
        for _ in range(rng.integers(N_HOLES[0], N_HOLES[1] + 1)):
            hx, hy = rand_xy(0.3)
            holes.append(rect_poly(hx, hy, rng.uniform(0, math.pi), rng.uniform(0.25, 0.45), rng.uniform(0.20, 0.35)))
        # 兩側黃色邊界線（貼地，在場地邊緣外側；線的內緣 = 場地邊界）
        xl0, xl1 = -0.4, L_FINISH + 0.4
        self.lines = [rect_poly((xl0 + xl1) / 2, self.y_lo - LINE_W / 2, 0.0, xl1 - xl0, LINE_W),
                      rect_poly((xl0 + xl1) / 2, self.y_hi + LINE_W / 2, 0.0, xl1 - xl0, LINE_W)]

        self.boxes, self.holes = boxes, holes
        self._raster()
        occ = self.occ_wall | self.occ_gate | self.occ_hole
        # 起點周圍淨空
        if self._circle_hits(occ, 0.0, 0.0, START_FREE_R):
            return False
        # 物體彼此不重疊（各自膨脹 5 cm 檢查）
        k = self._disk(0.05)
        masks = ([self._poly_mask([b.footprint() for b in cl]) for cl in clusters]
                 + [self._poly_mask([h]) for h in holes])
        acc = np.zeros_like(occ)
        for m in masks:
            md = cv2.dilate(m.astype(np.uint8), k).astype(bool)
            if (md & acc).any():
                return False
            acc |= m
        # 至少一個障礙物擋在直線路徑上
        ix0, ix1 = self.ij(0.3, 0)[0], self.ij(L_FINISH, 0)[0]
        jy0, jy1 = self.ij(0, -0.15)[1], self.ij(0, 0.15)[1]
        if not occ[ix0:ix1, min(jy0, jy1):max(jy0, jy1) + 1].any():
            return False
        # 直徑 S 的圓走得到終點（門擋住）；gate_only_path 時要「不鑽門就到不了、鑽門才到得了」
        blocked_with_gate = not self._reachable(occ, S_DIAM / 2)
        blocked_no_gate = not self._reachable(self.occ_wall | self.occ_hole, S_DIAM / 2)
        if gate_only_path:
            return blocked_with_gate and not blocked_no_gate
        return not blocked_with_gate

    # --- 柵格工具 ---
    def ij(self, x, y):
        return int(round((x + 0.5) / self.RES)), int(round((y - (self.y_lo - 0.3)) / self.RES))

    @property
    def shape(self):
        return int((L_FINISH + 1.0) / self.RES), int((self.W + 0.6) / self.RES)

    def _poly_mask(self, polys):
        m = np.zeros(self.shape, np.uint8)
        for p in polys:
            pts = np.array([self.ij(x, y)[::-1] for x, y in p], np.int32)
            cv2.fillPoly(m, [pts], 1)
        return m.astype(bool)

    def _disk(self, r):
        n = max(1, int(round(r / self.RES)))
        return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * n + 1, 2 * n + 1))

    def _raster(self):
        self.occ_wall = self._poly_mask([b.footprint() for b in self.boxes if b.kind in ('wall', 'gatewall')])
        self.occ_gate = self._poly_mask([b.footprint() for b in self.boxes if b.kind == 'gate'])
        self.occ_hole = self._poly_mask(self.holes)
        self.occ_line = self._poly_mask(self.lines)
        self.outside = np.ones(self.shape, bool)
        i0, j0 = self.ij(-0.5, self.y_lo)
        i1, j1 = self.ij(L_FINISH + 0.5, self.y_hi)
        self.outside[:, j0:j1] = False

    def _circle_hits(self, occ, x, y, r):
        m = np.zeros(self.shape, np.uint8)
        i, j = self.ij(x, y)
        cv2.circle(m, (j, i), int(round(r / self.RES)), 1, -1)
        return (occ & m.astype(bool)).any()

    def inflated(self, occ, r):
        return cv2.dilate((occ | self.outside).astype(np.uint8), self._disk(r)).astype(bool)

    def _reachable(self, occ, r):
        free = (~self.inflated(occ, r)).astype(np.uint8)
        i, j = self.ij(0, 0)
        if not free[i, j]:
            return False
        mask = np.zeros((free.shape[0] + 2, free.shape[1] + 2), np.uint8)
        cv2.floodFill(free, mask, (j, i), 2)
        return (free[self.ij(L_FINISH, 0)[0]:, :] == 2).any()

    def plan(self, r=0.17, through_gate=False):
        """上帝視角路徑：A*，離障礙物越近成本越高。回傳 [(x,y)...]。"""
        occ = self.occ_wall | self.occ_hole | (self.occ_gate if not through_gate else np.zeros_like(self.occ_gate))
        blocked = self.inflated(occ, r)
        dist = cv2.distanceTransform((~blocked).astype(np.uint8), cv2.DIST_L2, 5) * self.RES
        cost_extra = 3.0 * np.exp(-dist / 0.10)
        H, W = blocked.shape
        start = self.ij(0, 0)
        goal_i = self.ij(L_FINISH + 0.15, 0)[0]
        g = np.full((H, W), np.inf)
        g[start] = 0
        prev = {}
        pq = [(0.0, start)]
        nbr = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
        end = None
        while pq:
            f, (i, j) = heapq.heappop(pq)
            if i >= goal_i:
                end = (i, j)
                break
            gc = g[i, j]
            for di, dj in nbr:
                ni, nj = i + di, j + dj
                if 0 <= ni < H and 0 <= nj < W and not blocked[ni, nj]:
                    ng = gc + math.hypot(di, dj) * (1.0 + cost_extra[ni, nj])
                    if ng < g[ni, nj]:
                        g[ni, nj] = ng
                        prev[(ni, nj)] = (i, j)
                        heapq.heappush(pq, (ng + (goal_i - ni), (ni, nj)))
        if end is None:
            return None
        path = [end]
        while path[-1] in prev:
            path.append(prev[path[-1]])
        path.reverse()
        return [(i * self.RES - 0.5, j * self.RES + self.y_lo - 0.3) for i, j in path]

    def truth_polys(self):
        out = [(b.footprint(), b.kind) for b in self.boxes]
        out += [(h, 'hole') for h in self.holes]
        out += [(ln, 'line') for ln in self.lines]
        x0, x1 = -0.3, L_FINISH + 0.3
        out.append(([(x0, self.y_lo), (x1, self.y_lo), (x1, self.y_hi), (x0, self.y_hi)], 'field'))
        return out


class Renderer:
    def __init__(self, cam: CamParams, field: Field):
        self.cam, self.f = cam, field
        self.rays = RayTable(cam)
        # 地面黃洞查表（1 cm）
        self.hres = 0.01
        self.hx0, self.hy0 = -0.5, field.y_lo - 0.5
        hw, hh = int((field.W + 1.0) / self.hres), int((L_FINISH + 1.5) / self.hres)
        m = np.zeros((hh, hw), np.uint8)
        for p in field.holes + field.lines:
            pts = np.array([[(y - self.hy0) / self.hres, (x - self.hx0) / self.hres] for x, y in p], np.int32)
            cv2.fillPoly(m, [pts], 1)
        self.hole_map = m.astype(bool)

    def render(self, R_wc, t_wc):
        H, W = self.cam.height, self.cam.width
        d = self.rays.rays.reshape(-1, 3) @ R_wc.T
        n = d.shape[0]
        tbest = np.full(n, np.inf)
        cls = np.zeros(n, np.uint8)
        # 地面
        down = d[:, 2] < -1e-6
        s = np.where(down, -t_wc[2] / np.where(down, d[:, 2], -1), np.inf)
        px = t_wc[0] + d[:, 0] * s
        py = t_wc[1] + d[:, 1] * s
        ix = np.floor((px - self.hx0) / self.hres).astype(np.int64)
        iy = np.floor((py - self.hy0) / self.hres).astype(np.int64)
        inside = down & (ix >= 0) & (ix < self.hole_map.shape[0]) & (iy >= 0) & (iy < self.hole_map.shape[1])
        hole = np.zeros(n, bool)
        hole[inside] = self.hole_map[ix[inside], iy[inside]]
        tbest = np.where(down, s, np.inf)
        cls[hole] = HOLE
        # 盒子（牆、門桿、門柱）
        for b in self.f.boxes:
            c, sn = math.cos(-b.yaw), math.sin(-b.yaw)
            ox, oy = t_wc[0] - b.cx, t_wc[1] - b.cy
            olx, oly = c * ox - sn * oy, sn * ox + c * oy
            dlx = c * d[:, 0] - sn * d[:, 1]
            dly = sn * d[:, 0] + c * d[:, 1]
            dlz = d[:, 2]
            lo = np.array([-b.l / 2, -b.t / 2, b.z0])
            hi = np.array([b.l / 2, b.t / 2, b.z1])
            o = np.array([olx, oly, t_wc[2]])
            tmin = np.full(n, -np.inf)
            tmax = np.full(n, np.inf)
            for k, dk in enumerate((dlx, dly, dlz)):
                safe = np.where(np.abs(dk) < 1e-9, 1e-9, dk)
                t1 = (lo[k] - o[k]) / safe
                t2 = (hi[k] - o[k]) / safe
                tmin = np.maximum(tmin, np.minimum(t1, t2))
                tmax = np.minimum(tmax, np.maximum(t1, t2))
            hit = (tmax >= tmin) & (tmin > 0) & (tmin < tbest)
            tbest = np.where(hit, tmin, tbest)
            cls[hit] = b.cls
        return cls.reshape(H, W)


def colorize(cls):
    img = np.zeros(cls.shape + (3,), np.uint8)
    for c, bgr in CLASS_BGR.items():
        img[cls == c] = bgr
    return img


def seg_noise(cls, rng):
    """模擬色模不完美：各類別隨機侵蝕/膨脹 1 px，加極少雜點。"""
    out = cls.copy()
    k = np.ones((3, 3), np.uint8)
    for c in (WALL, GATE, HOLE):
        m = (cls == c).astype(np.uint8)
        r = rng.random()
        if r < 0.3:
            m2 = cv2.erode(m, k)
            out[(m == 1) & (m2 == 0)] = NONE
        elif r < 0.6:
            m2 = cv2.dilate(m, k)
            out[(m2 == 1) & (out == NONE)] = c
    salt = rng.random(cls.shape) < 0.0005
    out[salt & (out == NONE)] = rng.choice([WALL, GATE, HOLE])
    return out


class Head:
    def __init__(self, pan=2048.0, tilt=1450.0, speed=1500.0):
        self.pan, self.tilt = pan, tilt
        self.tp, self.tt = pan, tilt
        self.speed = speed
        self.settle = 0.0

    def goto(self, pan, tilt):
        self.tp, self.tt = float(pan), float(tilt)

    def update(self, dt):
        moved = False
        for a, tgt in (('pan', self.tp), ('tilt', self.tt)):
            cur = getattr(self, a)
            step = np.clip(tgt - cur, -self.speed * dt, self.speed * dt)
            if abs(step) > 0.5:
                moved = True
            setattr(self, a, cur + step)
        self.settle = 0.12 if moved else max(0.0, self.settle - dt)
        return moved or self.settle > 0


def scan_poses(pans_deg=(-60, -30, 0, 30, 60), tilts=(1650, 1500)):
    poses = []
    for i, t in enumerate(tilts):
        ps = pans_deg if i % 2 == 0 else pans_deg[::-1]
        for p in ps:
            poses.append((2048 + p / (360 / 4096), t))
    return poses


def make_xf(pe, pt):
    """真實世界座標 → 地圖座標，用「機器人相對位置」對齊：真實機器人 pt 對到估計機器人 pe。
    在這個對齊下，地圖跟真實的差異 = 機器人「相對自己」看錯多少，正是避障需要的。"""
    dyaw = pe[2] - pt[2]
    c, s = math.cos(dyaw), math.sin(dyaw)

    def xf(p):
        p = np.asarray(p, float).reshape(-1, 2)
        dx, dy = p[:, 0] - pt[0], p[:, 1] - pt[1]
        return np.stack([pe[0] + c * dx - s * dy, pe[1] + s * dx + c * dy], 1)
    return xf


def rel_metrics(mapper, field, dist_obs, occ_all, pe, pt, radius=1.0, miss_radius=0.6):
    """機器人身邊的地圖相對誤差：
    err：估計身邊 radius 內的障礙物格，換回真實世界後離真障礙物多遠；
    miss：真實身邊 miss_radius 內的障礙物格，地圖上 6 cm 內沒有障礙物格的比例（沒看到或放錯）。"""
    g, mp = mapper.grid, mapper.mp
    occ = (g.lo[:3] > 1.0).any(axis=0)
    ci, cj = np.nonzero(occ)
    cx = mp.x_min + (ci + 0.5) * mp.res
    cy = mp.y_min + (cj + 0.5) * mp.res
    near = np.hypot(cx - pe[0], cy - pe[1]) < radius
    inv = make_xf(pt, pe)                      # 地圖座標 → 真實世界
    w = inv(np.stack([cx[near], cy[near]], 1))
    fi = np.clip(np.round((w[:, 0] + 0.5) / Field.RES).astype(int), 0, dist_obs.shape[0] - 1)
    fj = np.clip(np.round((w[:, 1] - (field.y_lo - 0.3)) / Field.RES).astype(int), 0, dist_obs.shape[1] - 1)
    errs = dist_obs[fi, fj]
    ti, tj = np.nonzero(occ_all)
    tx, ty = ti * Field.RES - 0.5, tj * Field.RES + field.y_lo - 0.3
    tn = np.hypot(tx - pt[0], ty - pt[1]) < miss_radius
    miss = None
    if tn.any():
        m = make_xf(pe, pt)(np.stack([tx[tn], ty[tn]], 1))
        mi = np.floor((m[:, 0] - mp.x_min) / mp.res).astype(int)
        mj = np.floor((m[:, 1] - mp.y_min) / mp.res).astype(int)
        ok = (mi >= 0) & (mi < g.nx) & (mj >= 0) & (mj < g.ny)
        occd = cv2.dilate(occ.astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
        hit = np.zeros(len(mi), bool)
        hit[ok] = occd[mi[ok], mj[ok]]
        miss = float((~hit).mean())
    return errs, miss


def run(seed, out_dir, video=True, cam_err=False, fps=15.0, gate_only=False, verbose=True, no_match=False, max_time=150.0,
        head_mode='sweep', calib=True, rescan_every=0.7,
        match_walking=False, gait_err='low', use_lines=True, line_fix_y=False, mode='local', decay=0.3,
        never_stop=False, nod_deg=2.7, ns_drift=True, ns_wobble=True, ns_lpf=True, steady_deg=0.0):
    """never_stop：比賽中不停下來（2026-12-21 使用者）→ 掃描時原地踏步：步態晃動照樣有、會漂移，
    每個方向停 1.1 s；相機另有 IMU 量不到的點頭（std nod_deg，實機 t05_step 單幀牆距 std 7 cm ≈ 2.7°），
    IMU pitch 有走路假訊號、估計端先低通 0.5 s（同 obsmap_node）。"""
    rng = np.random.default_rng(seed)
    field = Field(rng, gate_only_path=gate_only)
    path = field.plan(through_gate=gate_only)
    if path is None:
        raise RuntimeError("上帝視角找不到路徑")
    true_cam = CamParams()
    est_cam = copy.deepcopy(true_cam)
    if cam_err:   # 估計端外參有誤差
        est_cam.neck_z += rng.uniform(-0.02, 0.02)
        est_cam.tilt_offset_deg += rng.uniform(-1.5, 1.5)
        est_cam.pan_offset_deg += rng.uniform(-1.0, 1.0)
    renderer = Renderer(true_cam, field)
    mapper = ObsMapper(est_cam, MapParams(match_enabled=not no_match, calib_kx=calib, calib_vy=calib,
                                          match_walking=match_walking, use_lines=use_lines, line_fix_y=line_fix_y,
                                          mode=mode, local_decay=decay))

    # 步態真實比例（估計端不知道）
    if gait_err == 'high':   # 完全沒校正：前進只有指令的 60~100%
        kx, ky, kth = rng.uniform(0.6, 1.0), rng.uniform(0.5, 1.0), rng.uniform(0.7, 1.2)
        drift_y = rng.normal(0, 0.003)            # m/步
        drift_th = rng.normal(0, 0.4)             # 度/步
    else:                    # 粗略校正過：±15%
        kx, ky, kth = rng.uniform(0.85, 1.15), rng.uniform(0.85, 1.15), rng.uniform(0.9, 1.1)
        drift_y = rng.normal(0, 0.0015)
        drift_th = rng.normal(0, 0.2)
    imu_yaw_drift = rng.normal(0, 0.3) / 60.0  # 度/秒

    dt = 1.0 / fps
    x = y = yaw = 0.0
    head = Head()
    poses = scan_poses()
    pose_i, dwell = 0, 0.0
    phase = 'scan'
    t = 0.0
    n_scans = 0
    last_scan_xy = (0.0, 0.0)
    cmd = (X0, Y0, 0.0)
    walk_t = 0.0
    gait_t = 0.0
    nod_phase = rng.uniform(0, 2 * math.pi)
    imu_lpf = None
    stay_drift = (rng.normal(0.004, 0.003), rng.normal(0, 0.003), rng.normal(0, 0.6))  # m/s, m/s, 度/s
    if not ns_drift:
        stay_drift = (0.0, 0.0, 0.0)
    tilt_toggle_t = 0.0
    path_np = np.array(path)
    truth_path, errs = [], []
    rel_errs, rel_miss = [], []
    frame_i = 0
    occ_all = field.occ_wall | field.occ_gate | field.occ_hole
    dist_obs = cv2.distanceTransform((~occ_all).astype(np.uint8), cv2.DIST_L2, 5) * Field.RES
    # 相對誤差的真值含邊界線（地圖上邊界線格也可能落在洞那層，位置對就不算錯）
    dist_obsl = cv2.distanceTransform((~(occ_all | field.occ_line)).astype(np.uint8), cv2.DIST_L2, 5) * Field.RES
    writer = None
    os.makedirs(out_dir, exist_ok=True)
    tag = f"seed{seed:03d}" + ("_camerr" if cam_err else "") + ("_gate" if gate_only else "")
    if video:
        map_w, map_h = mapper.grid.ny * 2, mapper.grid.nx * 2
        canvas_w, canvas_h = 640 + map_w, max(480, map_h)
        writer = cv2.VideoWriter(os.path.join(out_dir, tag + ".mp4"), cv2.VideoWriter_fourcc(*'mp4v'), fps, (canvas_w, canvas_h))
    t_proc = []
    n_match = n_try = 0
    scores = []

    while t < max_time:
        # ---------- 頭部排程 ----------
        if phase == 'scan':
            head.goto(*poses[pose_i])
        moving = head.update(dt)
        if phase == 'scan' and not moving:
            dwell += dt
            if dwell >= (1.1 if never_stop else 0.35):
                dwell = 0.0
                pose_i += 1
                if pose_i >= len(poses):
                    phase = 'walk'
                    n_scans += 1
                    last_scan_xy = (x, y)
                    head.goto(2048, 1600)
        if (phase == 'walk' and rescan_every > 0 and x < L_FINISH - 0.3
                and math.hypot(x - last_scan_xy[0], y - last_scan_xy[1]) >= rescan_every):
            phase = 'scan'      # 停下來再掃一次（較短：一排 5 個方向）
            poses = scan_poses(tilts=(1550,))
            pose_i, dwell = 0, 0.0
            cmd = (X0, Y0, 0.0)
        if phase == 'walk':
            tilt_toggle_t += dt
            if head_mode == 'toggle' and tilt_toggle_t > 1.2:      # 正前方，遠近交替
                tilt_toggle_t = 0.0
                head.goto(2048, 1450 if head.tt > 1500 else 1600)
            elif head_mode == 'sweep' and tilt_toggle_t > 0.8:     # 前、左前、前、右前輪流
                tilt_toggle_t = 0.0
                walk_head_i = (getattr(head, 'i', -1) + 1) % 4
                head.i = walk_head_i
                pan = (2048, 2048 + 450, 2048, 2048 - 450)[walk_head_i]
                tilt = (1600, 1550, 1450, 1550)[walk_head_i]
                head.goto(pan, tilt)

        # ---------- 上帝視角司機 + 真實步態 ----------
        roll = pitch = 0.0
        zb = 0.0
        nod = 0.0
        stepping = phase == 'walk' or never_stop
        if never_stop:
            gait_t += dt
            ph = 2 * math.pi * gait_t / STEP_T
            nod = nod_deg / 1.25 * math.sin(ph + nod_phase) + rng.normal(0, nod_deg * 0.6)
        if never_stop and phase == 'scan':
            # 原地踏步：會漂（每局固定的偏移），步態晃動照樣有
            x += (math.cos(yaw) * stay_drift[0] - math.sin(yaw) * stay_drift[1]) * dt
            y += (math.sin(yaw) * stay_drift[0] + math.cos(yaw) * stay_drift[1]) * dt
            yaw += math.radians(stay_drift[2]) * dt
            w = 1.0 if ns_wobble else 0.0
            roll = w * 3.0 * math.sin(ph / 2)
            pitch = w * (1.0 + 1.0 * math.sin(ph))
            zb = w * 0.006 * abs(math.sin(ph / 2))
            yaw_wobble = w * math.radians(1.5 * math.sin(ph / 2))
        if phase == 'walk':
            walk_t += dt
            d = np.hypot(path_np[:, 0] - x, path_np[:, 1] - y)
            k = int(np.argmin(d))
            look = path_np[min(len(path_np) - 1, k + 12)]
            a = math.atan2(look[1] - y, look[0] - x) - yaw
            a = (a + math.pi) % (2 * math.pi) - math.pi
            want_th = float(np.clip(math.degrees(a) * 0.5, -4.0, 4.0))          # 真實 度/步
            want_x = 0.026 * max(0.0, math.cos(a)) ** 4 if abs(a) < math.radians(35) else 0.0  # 真實 m/步
            cmd = (want_x / kx / CMD_TO_M + X0, Y0, want_th / kth)
            frac = dt / STEP_T
            dx_b = kx * (cmd[0] - X0) * CMD_TO_M * frac * (1 + rng.normal(0, 0.1))
            dy_b = (ky * (cmd[1] - Y0) * CMD_TO_M + drift_y) * frac
            dth = math.radians(kth * cmd[2] + drift_th) * frac
            x += math.cos(yaw) * dx_b - math.sin(yaw) * dy_b
            y += math.sin(yaw) * dx_b + math.cos(yaw) * dy_b
            yaw += dth
            ph = 2 * math.pi * walk_t / STEP_T
            roll = 3.0 * math.sin(ph / 2)
            pitch = 1.0 + 1.0 * math.sin(ph)
            zb = 0.006 * abs(math.sin(ph / 2))
            yaw_wobble = math.radians(1.5 * math.sin(ph / 2))
            if x >= L_FINISH + 0.12:
                break
        elif not (never_stop and phase == 'scan'):
            yaw_wobble = 0.0
        true_yaw = yaw + yaw_wobble

        # ---------- 真實相機 → 偽彩色畫面 ----------
        pan_r, tilt_r = true_cam.head_angles(head.pan, head.tilt)
        R, tc = camera_pose(true_cam, x, y, true_yaw, roll, pitch, pan_r, tilt_r + math.radians(nod), z_bob=zb)
        cls = seg_noise(renderer.render(R, tc), rng)
        img = colorize(cls)

        # ---------- 感測器讀值 ----------
        imu = (roll + rng.normal(0, 0.4), pitch + rng.normal(0, 0.4),
               math.degrees(true_yaw) + imu_yaw_drift * t + rng.normal(0, 0.2))
        if never_stop and ns_lpf:
            # 走路時 IMU 傾角有加速度假訊號（實機每幀修正反而更差）→ 估計端低通 0.5 s，同 obsmap_node
            art = 2.5 * math.sin(ph + 1.3) if stepping else 0.0
            raw = (imu[0], imu[1] + art)
            roll_raw = raw[0]
            imu_lpf = raw if imu_lpf is None else tuple(f + min(1.0, dt / 0.5) * (r - f) for f, r in zip(imu_lpf, raw))
            imu = (imu_lpf[0], imu_lpf[1], imu[2])
        pan_meas = round(head.pan + rng.normal(0, 1.5))
        tilt_meas = round(head.tilt + rng.normal(0, 1.5))
        walking = phase == 'walk' or never_stop
        in_place = never_stop and phase == 'scan'
        steady = True
        if in_place and steady_deg > 0 and imu_lpf is not None and ns_lpf:
            steady = abs(roll_raw - imu_lpf[0]) < steady_deg
        frac = dt / STEP_T
        odom = ((cmd[0] - X0) * CMD_TO_M * frac, (cmd[1] - Y0) * CMD_TO_M * frac) if walking and not in_place else (0.0, 0.0)

        t0 = time.perf_counter()
        matched = mapper.step(img, pan_meas, tilt_meas, imu, odom, head_moving=moving, walking=walking, dt=dt, in_place=in_place, steady=steady)
        t_proc.append(time.perf_counter() - t0)
        if walking and not in_place and not moving:
            n_try += 1
            n_match += int(matched)
            if mapper.loc.last_match:
                scores.append(mapper.loc.last_match[0])

        L = mapper.loc
        gp = mapper.global_pose()
        err = math.hypot(gp[0] - x, gp[1] - y)          # 「起點座標」的位置誤差（local 模式只拿來判斷離終點多遠）
        pe, pt = (L.x, L.y, L.yaw), (x, y, yaw)
        if phase == 'walk' and frame_i % 5 == 0:
            e_rel, miss = rel_metrics(mapper, field, dist_obsl, occ_all, pe, pt)
            rel_errs.append(e_rel)
            if miss is not None:
                rel_miss.append(miss)
        frame_i += 1
        ii, jj = field.ij(x, y)
        near = dist_obs[min(max(ii, 0), dist_obs.shape[0] - 1), min(max(jj, 0), dist_obs.shape[1] - 1)] < 0.6
        errs.append((t, err, math.degrees(abs(((L.yaw - yaw) + math.pi) % (2 * math.pi) - math.pi)), phase, near))
        truth_path.append((x, y, yaw))

        if writer is not None:
            cam_view = mapper.overlay(img, pan_meas, tilt_meas, imu)
            cam_view = cv2.resize(cam_view, (640, 480), interpolation=cv2.INTER_NEAREST)
            xf = make_xf(pe, pt)
            m = mapper.render(scale=2, truth=[(xf(p).tolist(), k) for p, k in field.truth_polys()], truth_pose=pe,
                              truth_path=[(px, py, 0.0) for px, py in xf([(a, b) for a, b, _ in truth_path])])
            canvas = np.zeros((canvas_h, canvas_w, 3), np.uint8)
            canvas[:, :640] = cam_view
            mh, mw = min(canvas_h, m.shape[0]), min(map_w, m.shape[1])
            canvas[:mh, 640:640 + mw] = m[:mh, :mw]
            lm = L.last_match
            txt = [f"t={t:5.1f}s {phase} err={err*100:4.1f}cm yaw_err={errs[-1][2]:3.1f}deg",
                   f"match={'Y' if matched else '-'} " + (f"score={lm[0]:.2f} n={lm[2]}" if lm else ""),
                   f"head pan={pan_meas} tilt={tilt_meas}{' MOVING' if moving else ''}"]
            for i, s in enumerate(txt):
                cv2.putText(canvas, s, (6, 16 + 16 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
            writer.write(canvas)
        t += dt

    if writer is not None:
        writer.release()
    L = mapper.loc
    pe, pt = (L.x, L.y, L.yaw), (x, y, yaw)
    xf = make_xf(pe, pt)
    final = mapper.render(scale=2, truth=[(xf(p).tolist(), k) for p, k in field.truth_polys()], truth_pose=pe,
                          truth_path=[(px, py, 0.0) for px, py in xf([(a, b) for a, b, _ in truth_path])])
    cv2.imwrite(os.path.join(out_dir, tag + "_map.png"), final)
    res = evaluate(mapper, field, errs, xf)
    re_all = np.concatenate(rel_errs) if rel_errs else np.zeros(0)
    res.update(rel_err_mean_cm=round(100 * float(re_all.mean()), 1) if re_all.size else None,
               rel_err_p95_cm=round(100 * float(np.percentile(re_all, 95)), 1) if re_all.size else None,
               rel_err_over10cm=round(float((re_all > 0.10).mean()), 3) if re_all.size else None,
               rel_miss=round(float(np.mean(rel_miss)), 3) if rel_miss else None,
               progress_err_final_cm=round(100 * abs(mapper.global_pose()[0] - x), 1), mode=mode, decay=decay)
    res.update(seed=seed, kx=round(kx, 2), ky=round(ky, 2), kth=round(kth, 2), cam_err=cam_err, gate_only=gate_only,
               reached=bool(x >= L_FINISH), sim_time=round(t, 1), gait_err=gait_err, match_walking=match_walking, use_lines=use_lines, field_w=round(field.W, 2), n_scans=n_scans, rescan_every=rescan_every, head_mode=head_mode,
               match_rate=round(n_match / max(1, n_try), 2),
               match_score_p10_50_90=[round(float(v), 2) for v in np.percentile(scores, [10, 50, 90])] if scores else None,
               proc_ms_mean=round(1000 * float(np.mean(t_proc)), 1), proc_ms_p95=round(1000 * float(np.percentile(t_proc, 95)), 1))
    with open(os.path.join(out_dir, tag + "_metrics.json"), "w") as fh:
        json.dump(res, fh, indent=1, ensure_ascii=False)
    if verbose:
        print(json.dumps(res, ensure_ascii=False))
    return res


def evaluate(mapper, field, errs, xf):
    """結束時的地圖品質（真實障礙物用 xf 換到地圖座標，以機器人相對位置對齊）；定位誤差。"""
    g, mp = mapper.grid, mapper.mp
    xs = mp.x_min + (np.arange(g.nx) + 0.5) * mp.res
    ys = mp.y_min + (np.arange(g.ny) + 0.5) * mp.res
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    # 真實障礙物柵格（地圖解析度）
    truth = np.zeros((g.nx, g.ny), np.uint8)
    truth_wall = np.zeros((g.nx, g.ny), np.uint8)
    truth_hole = np.zeros((g.nx, g.ny), np.uint8)
    def to_ij(p):
        q = xf(p)
        return np.stack([(q[:, 1] - mp.y_min) / mp.res, (q[:, 0] - mp.x_min) / mp.res], 1).astype(np.int32)
    for b in field.boxes:
        cv2.fillPoly(truth, [to_ij(b.footprint())], 1)
        if b.kind in ('wall', 'gatewall'):
            cv2.fillPoly(truth_wall, [to_ij(b.footprint())], 1)
    tw = truth_wall.astype(bool)
    for h in field.holes:
        cv2.fillPoly(truth_hole, [to_ij(h)], 1)
    tb = truth.astype(bool)
    dist_to_truth = cv2.distanceTransform((~tb).astype(np.uint8), cv2.DIST_L2, 5) * mp.res
    occ = g.occupied(0) | g.occupied(1)
    d = dist_to_truth[occ]
    free = (g.lo < -0.5).all(axis=0)
    hole_occ = g.occupied(2)
    th = truth_hole.astype(bool)
    e = np.array([r[1] for r in errs if r[3] == 'walk']) if any(r[3] == 'walk' for r in errs) else np.zeros(1)
    ey = np.array([r[2] for r in errs if r[3] == 'walk']) if any(r[3] == 'walk' for r in errs) else np.zeros(1)
    # 真實牆有多少被看到（真實牆格 4 cm 內有估計的牆格）
    occ_d = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5) * mp.res
    wall_seen = float((occ_d[tw] <= 0.04).mean()) if tw.any() else 0.0
    en = np.array([r[1] for r in errs if r[3] == 'walk' and r[4]])
    truth_line = np.zeros((g.nx, g.ny), np.uint8)
    for ln in field.lines:
        cv2.fillPoly(truth_line, [to_ij(ln)], 1)
    th_line_d = cv2.distanceTransform((1 - truth_line).astype(np.uint8), cv2.DIST_L2, 5) * mp.res
    # 估計的邊界線（在地圖座標）跟真的差多少：沿線取點查距離
    L = mapper.loc
    est_lines = list(mapper.loc.lines)
    line_errs = []
    for a, b in est_lines:
        xs_l = np.linspace(L.x - 0.5, L.x + 1.5, 21)
        ys_l = a + b * xs_l
        li = np.clip(((xs_l - mp.x_min) / mp.res).astype(int), 0, g.nx - 1)
        lj = np.clip(((ys_l - mp.y_min) / mp.res).astype(int), 0, g.ny - 1)
        line_errs.append(float(th_line_d[li, lj].mean()))
    # 估計的邊界線層有多少真的落在邊界線上（其餘是把洞誤判成線）
    line_occ = g.occupied(3)
    return dict(
        n_lines_found=len(est_lines),
        line_err_cm=round(100 * float(np.mean(line_errs)), 1) if line_errs else None,
        line_cells_on_truth=round(float((th_line_d[line_occ] < 0.06).mean()), 3) if line_occ.any() else None,
        loc_err_near_mean_cm=round(100 * float(en.mean()), 1) if en.size else None,
        loc_err_near_p95_cm=round(100 * float(np.percentile(en, 95)), 1) if en.size else None,
        wall_cells=int(occ.sum()),
        wall_err_mean_cm=round(100 * float(d.mean()), 1) if d.size else None,
        wall_err_p95_cm=round(100 * float(np.percentile(d, 95)), 1) if d.size else None,
        wall_within_5cm=round(float((d <= 0.05).mean()), 3) if d.size else None,
        truth_wall_seen=round(wall_seen, 3),
        truth_marked_free=round(float(free[tw].mean()), 3) if tw.any() else None,   # 危險：真的牆被標成空地（門桿下本來就看得到地板，不算）
        hole_precision=round(float(th[hole_occ].mean()), 3) if hole_occ.any() else None,
        hole_recall=round(float(hole_occ[th].mean()), 3) if th.any() else None,
        loc_err_final_cm=round(100 * float(e[-1]), 1),
        loc_err_mean_cm=round(100 * float(e.mean()), 1),
        loc_err_max_cm=round(100 * float(e.max()), 1),
        yaw_err_max_deg=round(float(ey.max()), 1),
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--batch', type=int, default=0, help='連跑幾局（seed 從 --seed 開始）')
    ap.add_argument('--out', default=os.path.expanduser('~/obsmap_sim_out'))
    ap.add_argument('--no-video', action='store_true')
    ap.add_argument('--cam_err', action='store_true', help='估計端相機外參加誤差')
    ap.add_argument('--gate_only', action='store_true', help='規則 OR-2.6：只有鑽門才過得去的場地')
    ap.add_argument('--no_match', action='store_true', help='關掉對地圖定位（只靠步態指令＋IMU，對照組）')
    ap.add_argument('--head', default='sweep', choices=['toggle', 'sweep'], help='走路時頭怎麼動')
    ap.add_argument('--rescan', type=float, default=0.7, help='每走幾公尺停下來掃一次頭（0 = 不停）')
    ap.add_argument('--no_calib', action='store_true', help='關掉線上步態校正')
    ap.add_argument('--no_lines', action='store_true', help='黃色不分邊界線/洞（對照用）')
    ap.add_argument('--line_fix_y', action='store_true', help='看到邊界線就直接修 y（模擬沒有比較好，對照用）')
    ap.add_argument('--mode', default='local', choices=['local', 'global'], help='地圖模式（local = 每次掃描重新置中）')
    ap.add_argument('--never_stop', action='store_true', help='比賽不停下來：掃描時原地踏步（相機點頭、IMU 假訊號）')
    ap.add_argument('--steady', type=float, default=0.0, help='原地踏步掃描只收 |roll 原始 − 低通| < 這個值（度）的幀；0 = 全收')
    ap.add_argument('--ns_off', default='', help='消融用：逗號分隔 drift,wobble,lpf 關掉哪些')
    ap.add_argument('--nod', type=float, default=2.7, help='--never_stop 時相機點頭 std（度）')
    ap.add_argument('--decay', type=float, default=0.3, help='local 模式每次重新置中時舊內容保留比例')
    ap.add_argument('--walk_match', action='store_true', help='走路中每張畫面也比對（模擬顯示會變差，對照用）')
    ap.add_argument('--gait_err', default='low', choices=['high', 'low'], help='high = 步態沒校正（60~100%%）；low = 粗略校正過（±15%%）')
    a = ap.parse_args()
    if a.batch <= 0:
        run(a.seed, a.out, video=not a.no_video, cam_err=a.cam_err, gate_only=a.gate_only, no_match=a.no_match, head_mode=a.head, calib=not a.no_calib, rescan_every=a.rescan, match_walking=a.walk_match, gait_err=a.gait_err, use_lines=not a.no_lines, line_fix_y=a.line_fix_y, mode=a.mode, decay=a.decay, never_stop=a.never_stop, nod_deg=a.nod, ns_drift='drift' not in a.ns_off, ns_wobble='wobble' not in a.ns_off, ns_lpf='lpf' not in a.ns_off, steady_deg=a.steady)
        return
    rows = []
    for s in range(a.seed, a.seed + a.batch):
        try:
            rows.append(run(s, a.out, video=not a.no_video, cam_err=a.cam_err, gate_only=a.gate_only, verbose=False, no_match=a.no_match, head_mode=a.head, calib=not a.no_calib, rescan_every=a.rescan, match_walking=a.walk_match, gait_err=a.gait_err, use_lines=not a.no_lines, line_fix_y=a.line_fix_y, mode=a.mode, decay=a.decay, never_stop=a.never_stop, nod_deg=a.nod, ns_drift='drift' not in a.ns_off, ns_wobble='wobble' not in a.ns_off, ns_lpf='lpf' not in a.ns_off, steady_deg=a.steady))
            r = rows[-1]
            print(f"seed {s:3d}  rel mean/p95 {r['rel_err_mean_cm']}/{r['rel_err_p95_cm']} cm  miss {r['rel_miss']}  progress {r['progress_err_final_cm']} cm  near mean/p95 {r['loc_err_near_mean_cm']}/{r['loc_err_near_p95_cm']} cm  loc mean/max {r['loc_err_mean_cm']:5.1f}/{r['loc_err_max_cm']:5.1f} cm  "
                  f"wall err mean {r['wall_err_mean_cm']} cm  within5 {r['wall_within_5cm']}  "
                  f"seen {r['truth_wall_seen']}  marked_free {r['truth_marked_free']}  match {r['match_rate']}  "
                  f"k=({r['kx']},{r['ky']},{r['kth']})  {r['proc_ms_mean']} ms", flush=True)
        except RuntimeError as e:
            print(f"seed {s}: {e}")
    keys = ['rel_err_mean_cm', 'rel_err_p95_cm', 'rel_err_over10cm', 'rel_miss', 'progress_err_final_cm',
            'sim_time', 'n_scans', 'n_lines_found', 'line_err_cm', 'line_cells_on_truth', 'loc_err_near_mean_cm', 'loc_err_near_p95_cm', 'loc_err_mean_cm', 'loc_err_max_cm', 'loc_err_final_cm', 'wall_err_mean_cm', 'wall_within_5cm',
            'truth_wall_seen', 'truth_marked_free', 'hole_precision', 'hole_recall', 'match_rate', 'proc_ms_mean']
    summ = {k: round(float(np.mean([r[k] for r in rows if r[k] is not None])), 3) for k in keys}
    summ['n'] = len(rows)
    print("平均:", json.dumps(summ, ensure_ascii=False))
    with open(os.path.join(a.out, f"batch_seed{a.seed}_n{a.batch}{'_camerr' if a.cam_err else ''}{'_gate' if a.gate_only else ''}{'_nomatch' if a.no_match else ''}_{a.head}_rescan{a.rescan}{'_nocalib' if a.no_calib else ''}{'_walkmatch' if a.walk_match else ''}_gait{a.gait_err}{'_nolines' if a.no_lines else ''}{'_linefixy' if a.line_fix_y else ''}_{a.mode}_d{a.decay}{'_neverstop_nod' + str(a.nod) if a.never_stop else ''}.json"), "w") as fh:
        json.dump(dict(summary=summ, rows=rows), fh, indent=1, ensure_ascii=False)


if __name__ == '__main__':
    main()
