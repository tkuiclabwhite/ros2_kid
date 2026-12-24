#!/usr/bin/env python3
# coding=utf-8
"""obsmap 核心：偽彩色影像 → 觀測點 → 分層佔據地圖 + 對地圖定位（不依賴 ROS）。

輸入影像格式 = image.py 發布的 /processed_image（bgr8，320x240，沒上色的像素是黑色）：
  藍牆 (128,0,128)、紅門 (255,255,0)、黃洞 (128,128,0)。

黃色有兩種：場地兩側的邊界線（長、直、跟前進方向平行）和黃洞（形狀不定、可能不只一個）。
投影到地面後用 RANSAC 找直線，夠長、夠直、方向接近 x 軸的算邊界線，其餘算洞。

定位：
  方向用 IMU yaw（相對起點）。位置先用步態指令粗估（誤差當很大），
  停下來掃描時把牆/門/洞點和「站著掃描建的地圖」比對修正（correlative scan matching），
  看到邊界線就直接修橫向位置 y（邊界線只能修跟它垂直的方向）。
"""
import math
from dataclasses import dataclass, replace

import cv2
import numpy as np

try:
    from .obsmap_geom import CamParams, RayTable, camera_pose, project_to_plane, world_to_pixel
except ImportError:  # 直接當腳本跑（模擬）
    from obsmap_geom import CamParams, RayTable, camera_pose, project_to_plane, world_to_pixel

NONE, WALL, GATE, HOLE = 0, 1, 2, 3
CLASS_BGR = {WALL: (128, 0, 128), GATE: (255, 255, 0), HOLE: (128, 128, 0)}


@dataclass
class MapParams:
    res: float = 0.02          # 格子大小 m
    x_min: float = -0.5        # 世界座標範圍（起點不一定在場地中央，y 留寬一點）
    x_max: float = 3.8
    y_min: float = -3.4      # 場地最寬 4 m、起點最多偏 30% → 邊界最遠約 ±3.2 m
    y_max: float = 3.4
    gate_z: float = 0.30       # 紅門下緣離地高度（規則：約 30 cm）
    col_step: int = 2          # 找牆底邊時每幾行取一行
    free_step: int = 4         # 空地取樣間隔（像素）
    hole_step: int = 2
    gap_px: int = 2            # 牆底邊下方要有幾個像素是地板才算接地點
    max_wall_range: float = 2.5
    max_free_range: float = 1.8
    l_occ: float = 0.85
    l_free: float = -0.35
    l_clamp: float = 4.0
    # 定位
    match_min_pts: int = 25
    match_max_r: float = 0.50  # 搜尋半徑上限 m
    match_step: float = 0.01
    max_scan_frames: int = 300   # 原地踏步掃描每個方向停 1~3 s（多幀平均壓相機晃動）
    in_place_keep_every: int = 2  # 原地踏步時每幾幀收一幀：30 fps → 15 fps，300 幀 ≈ 20 秒；
                                  # end_scan 346 幀在桌機要 0.95 s，Orin 更慢，合併時節點不處理新影像
    match_fix_yaw: bool = False   # 比對要不要順便修 yaw；模擬顯示會累積錯誤，預設只信 IMU
    match_min_score: float = 0.45
    match_min_score_wide: float = 0.35
    match_min_gain: float = 0.05
    odom_sigma0: float = 0.02
    odom_sigma_frac: float = 0.5   # 步態估計誤差 ≈ 走的距離 × 50%
    prior_weight: float = 0.5
    match_enabled: bool = True
    match_walking: bool = False  # 走路中每張畫面也比對；模擬顯示單張比對容易鎖錯，預設只在停下來掃描時比對
    # 走路中（沒比對成功、定位夠確定時）寫地圖的權重。模擬用 0.4；2026-12-21 實機原地踏步時牆的投影
    # 每幀跳 ±9 cm（std，相機晃＋動態模糊），還整體偏近 → 實機預設 0：走路只用來定位，停下來掃才寫。
    walk_write_weight: float = 0.0
    calib_kx: bool = True      # 用比對結果線上估計步態前進比例
    calib_vy: bool = True      # 用比對結果線上估計橫向漂移
    calib_min_score: float = 0.6
    # 黃色邊界線
    use_lines: bool = True         # 黃色分成邊界線/洞兩層（規劃要知道哪裡是邊界）
    line_fix_y: bool = False       # 看到邊界線就直接修 y；30 局模擬沒有比較好（邊界線已在比對裡），預設關
    line_min_len: float = 0.7      # 投影後沿 x 方向至少多長才算邊界線
    line_max_side_frac: float = 0.4  # 線兩側 3~12 cm 內的黃點 / 線上的點，超過就是洞不是線
    line_max_angle_deg: float = 15.0
    line_inlier_d: float = 0.03
    line_min_pts: int = 25
    line_gain_scan: float = 0.8
    line_gain_walk: float = 0.3
    line_max_innov: float = 0.5
    line_max_innov_walk: float = 0.25
    # 地圖模式
    #   'local'：每次停下來掃描都以機器人當下位置當新原點；新掃描直接寫入（相對自己一定準），
    #            舊內容用「跟上次掃描比對」（比對失敗就用步態）搬過來，並淡化。
    #   'global'：整場一個座標系（舊做法；鑽門場地過門後誤差會一直累積）。
    mode: str = 'local'
    local_x_min: float = -1.5     # local 模式地圖範圍（相對目前原點）
    local_x_max: float = 3.0
    local_decay: float = 0.3      # 每次重新置中時，舊內容 log-odds 乘上這個數（模擬 30 局：0.3 比 0.85 好）


def decode_classes(img_bgr, tol=12, min_area=12):
    """偽彩色影像 → 類別圖 (H,W) uint8。面積小於 min_area 像素的色塊當雜點丟掉。"""
    cls = np.zeros(img_bgr.shape[:2], np.uint8)
    im = img_bgr.astype(np.int16)
    for c, bgr in ((HOLE, CLASS_BGR[HOLE]), (WALL, CLASS_BGR[WALL]), (GATE, CLASS_BGR[GATE])):
        m = np.all(np.abs(im - np.array(bgr, np.int16)) <= tol, axis=2).astype(np.uint8)
        if min_area > 1 and m.any():
            n, lab, stats, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
            keep = np.zeros(n, bool)
            keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= min_area
            m = keep[lab]
        cls[m.astype(bool)] = c
    return cls


@dataclass
class Observation:
    wall: np.ndarray     # (N,2) 身體座標（只轉 roll/pitch/頭，x,y,yaw 都 = 0）
    gate: np.ndarray
    hole: np.ndarray
    free: np.ndarray
    rng: dict            # 各類別每個點到相機的水平距離


class Perception:
    def __init__(self, cam: CamParams, mp: MapParams):
        self.cam, self.mp = cam, mp
        self.rays = RayTable(cam)

    def observe(self, cls, roll_deg, pitch_deg, pan, tilt):
        """類別圖 → 身體座標下的觀測點（之後再用估計的 x,y,yaw 轉到世界座標）。"""
        cam, mp = self.cam, self.mp
        self.rays.update()
        H = cls.shape[0] - cam.ignore_bottom_rows
        c = cls[:H]
        R, t = camera_pose(cam, 0.0, 0.0, 0.0, roll_deg, pitch_deg, pan, tilt)
        floorlike = (c == NONE) | (c == HOLE)

        def edges(mask, need_floor_below):
            below_not = np.ones_like(mask)
            below_not[:-1] = ~mask[1:]
            e = mask & below_not                       # 色塊在這一行的最下緣
            if need_floor_below:
                ok = np.zeros_like(mask)
                ok[:-mp.gap_px] = True
                for k in range(1, mp.gap_px + 1):
                    sh = np.zeros_like(mask)
                    sh[:-k] = floorlike[k:]
                    ok &= sh
                cut = np.zeros_like(mask)
                cut[-1] = mask[-1]                     # 被畫面底部切掉：接地點更近，保守地用最底列
                e = (e & ok) | cut
            sub = np.zeros_like(e)
            sub[:, ::mp.col_step] = e[:, ::mp.col_step]
            return sub

        out = {}
        for name, m, z, need in (('wall', c == WALL, 0.0, True), ('gate', c == GATE, mp.gate_z, False)):
            vv, uu = np.nonzero(edges(m, need))
            pts, ok, rng = project_to_plane(R, t, self.rays.rays[vv, uu], z)
            ok &= rng <= mp.max_wall_range
            out[name] = pts[ok]
            out['r_' + name] = rng[ok]

        hs = np.zeros_like(c, bool)
        hs[::mp.hole_step, ::mp.hole_step] = True
        vv, uu = np.nonzero((c == HOLE) & hs)
        pts, ok, rng = project_to_plane(R, t, self.rays.rays[vv, uu], 0.0)
        ok &= rng <= mp.max_wall_range
        out['hole'], out['r_hole'] = pts[ok], rng[ok]

        fs = np.zeros_like(c, bool)
        fs[::mp.free_step, ::mp.free_step] = True
        vv, uu = np.nonzero((c == NONE) & fs)
        pts, ok, rng = project_to_plane(R, t, self.rays.rays[vv, uu], 0.0)
        ok &= rng <= mp.max_free_range
        out['free'], out['r_free'] = pts[ok], rng[ok]
        return Observation(out['wall'], out['gate'], out['hole'], out['free'],
                           {k: out['r_' + k] for k in ('wall', 'gate', 'hole', 'free')})


def transform(pts, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]], 1)


def find_lines(pts, mp: MapParams, max_lines=2, seed=0):
    """世界座標的黃色點 → 邊界線 [(a, b, inlier_mask)]，y = a + b·x。
    條件：方向離 x 軸不超過 line_max_angle_deg、沿 x 至少 line_min_len、內點夠多。"""
    out = []
    n = len(pts)
    if n < mp.line_min_pts:
        return out
    rng = np.random.default_rng(seed)
    remaining = np.ones(n, bool)
    tmax = math.tan(math.radians(mp.line_max_angle_deg))
    for _ in range(max_lines):
        idx = np.nonzero(remaining)[0]
        if len(idx) < mp.line_min_pts:
            break
        P = pts[idx]
        best_cnt, best = 0, None
        for _ in range(80):
            i, j = rng.choice(len(P), 2, replace=False)
            dx, dy = P[j] - P[i]
            if abs(dx) < 0.05 or abs(dy / dx) > tmax:
                continue
            b = dy / dx
            a = P[i, 1] - b * P[i, 0]
            d = np.abs(P[:, 1] - (a + b * P[:, 0])) / math.sqrt(1 + b * b)
            inl = d < mp.line_inlier_d
            c = int(inl.sum())
            if c > best_cnt:
                best_cnt, best = c, inl
        if best is None or best_cnt < mp.line_min_pts:
            break
        X, Y = P[best, 0], P[best, 1]
        if X.max() - X.min() < mp.line_min_len:
            break
        b, a = np.polyfit(X, Y, 1)
        if abs(b) > tmax:
            break
        d = np.abs(pts[:, 1] - (a + b * pts[:, 0])) / math.sqrt(1 + b * b)
        within_x = (pts[:, 0] > X.min()) & (pts[:, 0] < X.max())
        side = within_x & (d > mp.line_inlier_d) & (d < 0.12)
        if side.sum() > mp.line_max_side_frac * best_cnt:   # 線旁邊還有一大片黃 → 是洞的邊
            remaining[idx[best]] = False
            continue
        inl_all = remaining & (d < mp.line_inlier_d * 1.5) & (pts[:, 0] > X.min() - 0.1) & (pts[:, 0] < X.max() + 0.1)
        out.append((float(a), float(b), inl_all))
        remaining &= ~inl_all
    return out


def split_lines(obs_w, rng_w, lines):
    """把黃色點分成邊界線和洞。"""
    h = obs_w['hole']
    m = np.zeros(len(h), bool)
    for _, _, inl in lines:
        m |= inl
    obs_w = dict(obs_w)
    rng_w = dict(rng_w)
    obs_w['line'], rng_w['line'] = h[m], rng_w['hole'][m]
    obs_w['hole'], rng_w['hole'] = h[~m], rng_w['hole'][~m]
    return obs_w, rng_w


class LayeredGrid:
    """牆/門/洞/邊界線各一層 log-odds；看到地板就四層一起扣。"""

    def __init__(self, mp: MapParams):
        self.mp = mp
        self.nx = int(round((mp.x_max - mp.x_min) / mp.res))
        self.ny = int(round((mp.y_max - mp.y_min) / mp.res))
        self.lo = np.zeros((4, self.nx, self.ny), np.float32)   # [牆, 門, 洞, 邊界線]
        self.anchor = np.zeros_like(self.lo)  # 只有「站著掃描」寫入，定位比對只跟這份比
        self._lik = None

    def idx(self, pts):
        ix = np.floor((pts[:, 0] - self.mp.x_min) / self.mp.res).astype(np.int64)
        iy = np.floor((pts[:, 1] - self.mp.y_min) / self.mp.res).astype(np.int64)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        return ix[ok], iy[ok]

    def _flat_w(self, pts, w):
        """點 → (不重複的格子編號, 該格最大權重)。"""
        ix = np.floor((pts[:, 0] - self.mp.x_min) / self.mp.res).astype(np.int64)
        iy = np.floor((pts[:, 1] - self.mp.y_min) / self.mp.res).astype(np.int64)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        f = ix[ok] * self.ny + iy[ok]
        w = w[ok]
        if f.size == 0:
            return f, w
        order = np.lexsort((-w, f))
        f, w = f[order], w[order]
        first = np.ones(f.size, bool)
        first[1:] = f[1:] != f[:-1]
        return f[first], w[first]

    def range_weight(self, r):
        """近的觀測比較準：0.6 m 內權重 1，到 max_wall_range 線性降到 0.25。"""
        mp = self.mp
        return np.clip(1.0 - 0.75 * (r - 0.6) / max(0.1, mp.max_wall_range - 0.6), 0.25, 1.0)

    def update(self, obs_w, rng_w, weight=1.0, anchor=False):
        mp = self.mp
        targets = (self.lo, self.anchor) if anchor else (self.lo,)
        hit_all = []
        for layer, key in ((0, 'wall'), (1, 'gate'), (2, 'hole'), (3, 'line')):
            if key not in obs_w:
                continue
            f, w = self._flat_w(obs_w[key], self.range_weight(rng_w[key]))
            hit_all.append(f)
            for arr in targets:
                v = arr[layer].reshape(-1)
                v[f] += mp.l_occ * weight * w
        hits = np.unique(np.concatenate(hit_all)) if hit_all else np.zeros(0, np.int64)
        f, w = self._flat_w(obs_w['free'], self.range_weight(rng_w['free']))
        keep = ~np.isin(f, hits)
        f, w = f[keep], w[keep]
        for arr in targets:
            for layer in range(arr.shape[0]):
                v = arr[layer].reshape(-1)
                v[f] += mp.l_free * weight * w
            np.clip(arr, -mp.l_clamp, mp.l_clamp, out=arr)
        if anchor:
            self._lik = None

    def occupied(self, layer, thr=1.0):
        return self.lo[layer] > thr

    def likelihood(self):
        """定位用的似然場：牆、門、洞的佔據格模糊後取最大。"""
        if self._lik is None:
            a = self.anchor > 1.0
            occ = np.maximum.reduce([a[0].astype(np.float32), a[1].astype(np.float32),
                                     0.6 * a[2].astype(np.float32), 0.6 * a[3].astype(np.float32)])
            self._lik = cv2.GaussianBlur(occ, (0, 0), 1.5)
            m = self._lik.max()
            if m > 0:
                self._lik /= m
            # 比對基準裡「看過」的區域（空地或障礙物），新區域的點不算分
            seen = (np.abs(self.anchor) > 0.5).any(axis=0).astype(np.uint8)
            self._known = cv2.dilate(seen, np.ones((5, 5), np.uint8)).astype(bool)
        return self._lik

    def n_anchor(self):
        return int((self.anchor > 1.0).sum())


class Localizer:
    """位置 = 步態估計（線上校正比例）＋ 對地圖比對修正；方向 = IMU yaw ＋ 比對累積的偏移。"""

    def __init__(self, mp: MapParams):
        self.mp = mp
        self.x = self.y = 0.0
        self.yaw = 0.0
        self.yaw_off = 0.0        # 比對修正累積的 yaw 偏移（IMU 漂移）
        self.sigma = mp.odom_sigma0
        self.kx = 1.0             # 線上估計：實際前進 / 指令前進
        self.vy = 0.0             # 線上估計：走路時的橫向漂移 m/s（身體座標）
        self.last_match = None    # (score, gain, n_pts, dx, dy)
        self._nom_since = 0.0     # 上次比對成功後，指令累積的前進距離
        self._t_since = 0.0       # 上次比對成功後，走路累積的時間
        self._unmatched_t = 0.0
        self.lines = []           # 已知邊界線 [(a, b)]，世界座標 y = a + b·x
        self.last_line = None     # (修正量 m, 第幾條)

    def line_correct(self, meas, gain, max_innov=None):
        """meas：用目前位置轉到世界座標後找到的線 [(a, b, mask)]。回傳有沒有修正。"""
        mp = self.mp
        max_innov = mp.line_max_innov if max_innov is None else max_innov
        did = False
        for a, b, _ in meas:
            ym = a + b * self.x
            dists = [abs(ym - (ak + bk * self.x)) for ak, bk in self.lines]
            k = int(np.argmin(dists)) if dists else -1
            if k >= 0 and dists[k] < max_innov:
                innov = ym - (self.lines[k][0] + self.lines[k][1] * self.x)
                self.y -= gain * innov
                self.last_line = (innov, k)
                did = True
            elif len(self.lines) < 2 and self.sigma < 0.06 and all(d > 1.0 for d in dists):
                self.lines.append((a, b))      # 位置還準的時候第一次看到 → 記下來當基準
        return did

    def predict(self, dx_nom, dy_nom, yaw_imu, dt=0.0, walking=False):
        """dx_nom/dy_nom：步態指令換算的位移（身體座標，未校正）；yaw_imu：相對起點的 IMU yaw（弧度）。"""
        self.yaw = yaw_imu + self.yaw_off
        dx = self.kx * dx_nom
        dy = dy_nom + (self.vy * dt if walking else 0.0)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += c * dx - s * dy
        self.y += s * dx + c * dy
        if walking:
            self._nom_since += dx_nom
            self._t_since += dt
            self._unmatched_t += dt
        # 步態誤差是系統性的（比例錯就一直錯），不確定度線性累加，不是平方和
        self.sigma += self.mp.odom_sigma_frac * math.hypot(dx, dy) + 0.004 * dt * walking

    def _search(self, pts, lik, known, grid, cx0, cy0, yaw0, offs, yaws_deg):
        mp = self.mp
        ox, oy = np.meshgrid(offs, offs, indexing='ij')
        ox, oy = ox.ravel(), oy.ravel()
        prior = np.minimum(mp.prior_weight * (ox ** 2 + oy ** 2) / (2.0 * max(self.sigma, 0.01) ** 2), 1.0)
        best = (-1e9, 0.0, 0.0, 0.0, 0.0)
        for dyaw_deg in yaws_deg:
            p = transform(pts, cx0, cy0, yaw0 + math.radians(dyaw_deg))
            ix = np.floor((p[None, :, 0] + ox[:, None] - mp.x_min) / mp.res).astype(np.int64)
            iy = np.floor((p[None, :, 1] + oy[:, None] - mp.y_min) / mp.res).astype(np.int64)
            inside = (ix >= 0) & (ix < grid.nx) & (iy >= 0) & (iy < grid.ny)
            cix, ciy = np.clip(ix, 0, grid.nx - 1), np.clip(iy, 0, grid.ny - 1)
            kn = inside & known[cix, ciy]
            val = np.where(kn, lik[cix, ciy], 0.0)
            nk = kn.sum(axis=1)
            raw = np.where(nk >= mp.match_min_pts, val.sum(axis=1) / np.maximum(nk, 1), 0.0)
            score = raw - 0.1 * prior - 0.01 * abs(dyaw_deg)
            k = int(np.argmax(score))
            if score[k] > best[0]:
                best = (score[k], ox[k], oy[k], math.radians(dyaw_deg), raw[k])
        return best

    def correct(self, grid: LayeredGrid, pts, wide=False):
        """pts：身體座標（已轉成目前 yaw 的方向）的牆/門/洞點。wide=True 給停下來掃描的多視角合併點。"""
        mp = self.mp
        self.last_match = None
        if len(pts) < mp.match_min_pts or grid.n_anchor() < 30:
            return False
        nmax = 400 if wide else 200
        if len(pts) > nmax:
            pts = pts[np.random.default_rng(0).choice(len(pts), nmax, replace=False)]
        lik = grid.likelihood()
        known = grid._known
        # 粗搜：3 cm 一格，半徑看不確定度（最多 match_max_r）
        r = min(mp.match_max_r, max(0.10 if wide else 0.06, 3.0 * self.sigma))
        coarse = np.arange(-r, r + 1e-9, 0.03)
        if mp.match_fix_yaw:
            yaws = (-4.0, -2.0, 0.0, 2.0, 4.0) if wide else (-3.0, -1.5, 0.0, 1.5, 3.0)
        else:
            yaws = (0.0,)
        _, dx, dy, dyaw, _ = self._search(pts, lik, known, grid, self.x, self.y, self.yaw, coarse, yaws)
        # 細搜：1 cm 一格，在粗搜結果附近
        fine = np.arange(-0.03, 0.03 + 1e-9, 0.01)
        _, fx, fy, fyaw, raw = self._search(pts, lik, known, grid, self.x + dx, self.y + dy, self.yaw + dyaw, fine,
                                            (-0.75, 0.0, 0.75) if mp.match_fix_yaw else (0.0,))
        dx, dy, dyaw = dx + fx, dy + fy, dyaw + fyaw
        base = self._search(pts, lik, known, grid, self.x, self.y, self.yaw, np.zeros(1), (0.0,))[4]
        self.last_match = (raw, raw - base, len(pts), dx, dy)
        if raw < (mp.match_min_score_wide if wide else mp.match_min_score) or raw - base < -1e-6:
            return False
        # 線上校正步態：修正量投影到身體前後/左右
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        along, lat = c * dx + s * dy, -s * dx + c * dy
        good = raw >= mp.calib_min_score and raw - base >= 0.1
        if good and mp.calib_kx and self._nom_since > 0.10:
            k_meas = (self.kx * self._nom_since + along) / self._nom_since
            self.kx = float(np.clip(0.85 * self.kx + 0.15 * k_meas, 0.5, 1.3))
        if good and mp.calib_vy and self._t_since > 1.0:
            self.vy = float(np.clip(self.vy + 0.15 * lat / self._t_since, -0.012, 0.012))
        self._nom_since = self._t_since = self._unmatched_t = 0.0
        self.x += dx
        self.y += dy
        self.yaw += dyaw
        self.yaw_off += dyaw
        # 停下來的多視角比對很可靠；走路中單張比對只把不確定度減半
        self.sigma = mp.odom_sigma0 if wide else max(mp.odom_sigma0, 0.5 * self.sigma)
        return True


class ObsMapper:
    """一次一張畫面：observe → (定位) → 更新地圖。"""

    def __init__(self, cam: CamParams = None, mp: MapParams = None):
        self.cam = cam or CamParams()
        mp = mp or MapParams()
        if mp.mode == 'local':
            mp = replace(mp, x_min=mp.local_x_min, x_max=mp.local_x_max)
        self.mp = mp
        self.origin_w = [0.0, 0.0]   # 目前地圖原點在「起點座標」的估計位置（local 模式會一直往前搬）
        self.perc = Perception(self.cam, self.mp)
        self.grid = LayeredGrid(self.mp)
        self.loc = Localizer(self.mp)
        self.yaw0 = None
        self.path = []
        self.last_obs_w = None
        self.scan_buf = []        # 站著不動時的觀測，等 end_scan() 一起比對、寫入
        self._ip_count = 0
        self.last_scan_match = None

    def reset(self):
        self.grid = LayeredGrid(self.mp)
        self.loc = Localizer(self.mp)
        self.yaw0 = None
        self.path = []
        self.scan_buf = []
        self.origin_w = [0.0, 0.0]

    def global_pose(self):
        """估計的「起點座標」位置（local 模式 = 原點 + 地圖內位置）。x 用來判斷離終點多遠。"""
        L = self.loc
        return (self.origin_w[0] + L.x, self.origin_w[1] + L.y, L.yaw)

    def _recenter(self):
        """local 模式：把地圖原點搬到機器人目前位置（整格平移），舊內容淡化。"""
        g, mp, L = self.grid, self.mp, self.loc
        si = int(round(L.x / mp.res))
        sj = int(round(L.y / mp.res))
        for arr in (g.lo, g.anchor):
            out = np.zeros_like(arr)
            ni, nj = arr.shape[1], arr.shape[2]
            src_i = slice(max(0, si), min(ni, ni + si))
            dst_i = slice(max(0, -si), min(ni, ni - si))
            src_j = slice(max(0, sj), min(nj, nj + sj))
            dst_j = slice(max(0, -sj), min(nj, nj - sj))
            out[:, dst_i, dst_j] = arr[:, src_i, src_j] * mp.local_decay
            arr[...] = out
        g._lik = None
        dx, dy = si * mp.res, sj * mp.res
        self.origin_w[0] += dx
        self.origin_w[1] += dy
        L.x -= dx
        L.y -= dy
        L.lines = [(a + b * dx - dy, b) for a, b in L.lines]

    def end_scan(self):
        """停下來掃描結束：多視角合併比對一次（第一次掃描在原點，不比對），再寫進地圖和比對基準。"""
        if not self.scan_buf:
            return False
        L = self.loc
        yaw_before = L.yaw
        matched = False
        self.last_scan_match = None
        if self.grid.n_anchor() >= 30 and self.mp.match_enabled:
            pts = np.concatenate([transform(np.concatenate([o.wall, o.gate, o.hole[::3]]), 0.0, 0.0, yc - L.yaw)
                                  for o, yc in self.scan_buf])
            matched = L.correct(self.grid, pts, wide=True)
            self.last_scan_match = L.last_match
        first = self.grid.n_anchor() < 30
        if self.mp.mode == 'local':
            # 新掃描以「現在的自己」為準：先把原點搬過來，舊內容（剛剛比對過或用步態推）跟著平移、淡化
            self._recenter()
            yaw_before = L.yaw
        lines = []
        if self.mp.use_lines:
            hw = np.concatenate([transform(o.hole, L.x, L.y, L.yaw + (yc - yaw_before)) for o, yc in self.scan_buf])
            lines = find_lines(hw, self.mp)
            if self.mp.line_fix_y:
                L.line_correct(lines, self.mp.line_gain_scan)   # 只修 y，不改不確定度（x 還是不知道）
            elif self.mp.mode == 'local':
                # 局部地圖：邊界線以「這次看到的」為準（舊的是靠步態推過來的，會飄）
                for a, b, _ in lines:
                    d = [abs((a - ak) + (b - bk) * L.x) for ak, bk in L.lines]
                    k = int(np.argmin(d)) if d else -1
                    if k >= 0 and d[k] < 0.6:
                        L.lines[k] = (a, b)
                    elif len(L.lines) < 2:
                        L.lines.append((a, b))
            else:
                L.line_correct([], 0.0)
                for a, b, _ in lines:   # 只記錄邊界線位置（給規劃/除錯用）
                    if len(L.lines) < 2 and L.sigma < 0.06 and all(abs((a - ak) + (b - bk) * L.x) > 1.0 for ak, bk in L.lines):
                        L.lines.append((a, b))
        local = self.mp.mode == 'local'
        anchor_ok = first or matched or L.sigma < 0.03 or local
        for o, yc in self.scan_buf:
            ow = {k: transform(getattr(o, k), L.x, L.y, L.yaw + (yc - yaw_before)) for k in ('wall', 'gate', 'hole', 'free')}
            rw = o.rng
            if self.mp.use_lines:
                ow, rw = split_lines(ow, rw, find_lines(ow['hole'], self.mp))
            self.grid.update(ow, rw, weight=1.0 if anchor_ok else 0.3, anchor=anchor_ok)
            self.last_obs_w = ow
        self.scan_buf = []
        if local:
            L.sigma = self.mp.odom_sigma0
        return matched

    def step(self, img_bgr, head_pan_tick, head_tilt_tick, imu_rpy_deg, odom_dxdy,
             head_moving=False, walking=False, dt=0.0, in_place=False, steady=True):
        """img_bgr: /processed_image；imu_rpy_deg: (roll, pitch, yaw)；
        odom_dxdy: 這段時間步態指令換算的位移（身體座標 m，未校正）；dt: 距上一張的秒數。
        in_place: 步態開著但指令是原地踏步（比賽中不會停下來，2026-12-21）→ 當成掃描，畫面收進 scan_buf，
        開始移動（walking 且非 in_place）才合併寫地圖；多幀平均壓掉踏步時相機的晃動。
        steady: 原地踏步時這幀身體夠正（呼叫端用 IMU roll 原始值 vs 低通值判斷）；不正的幀不收。"""
        moving_gait = walking and not in_place
        roll, pitch, yaw_deg = imu_rpy_deg
        if self.yaw0 is None:
            self.yaw0 = yaw_deg
        yaw = math.radians(yaw_deg - self.yaw0)
        self.loc.predict(odom_dxdy[0], odom_dxdy[1], yaw, dt=dt, walking=moving_gait)
        matched = False
        if moving_gait and self.scan_buf:
            matched = self.end_scan()
        if in_place:
            self._ip_count += 1
        if in_place and (not steady or self._ip_count % max(1, self.mp.in_place_keep_every)):
            self.path.append(self.global_pose())
            return matched
        if not head_moving:
            pan, tilt = self.cam.head_angles(head_pan_tick, head_tilt_tick)
            obs = self.perc.observe(decode_classes(img_bgr), roll, pitch, pan, tilt)
            if not moving_gait:
                self.scan_buf.append((obs, self.loc.yaw))
                if len(self.scan_buf) > self.mp.max_scan_frames:   # 開跑前站很久：只留最近的
                    self.scan_buf.pop(0)
                self.path.append(self.global_pose())
                return False
            if self.mp.match_enabled and self.mp.match_walking:
                matched = self.loc.correct(self.grid, np.concatenate([obs.wall, obs.gate, obs.hole[::3]])) or matched
            L = self.loc
            rng_w = obs.rng
            if self.mp.use_lines:
                if self.mp.line_fix_y:
                    lines = find_lines(transform(obs.hole, L.x, L.y, L.yaw), self.mp)
                    L.line_correct(lines, self.mp.line_gain_walk, self.mp.line_max_innov_walk)
            obs_w = {k: transform(getattr(obs, k), L.x, L.y, L.yaw) for k in ('wall', 'gate', 'hole', 'free')}
            if self.mp.use_lines:
                obs_w, rng_w = split_lines(obs_w, rng_w, find_lines(obs_w['hole'], self.mp))
            # 不確定自己在哪時不寫地圖，免得把錯位的牆/空地寫進去
            if not walking or matched:
                w = 1.0
            elif self.loc.sigma < 0.04:
                w = self.mp.walk_write_weight
            else:
                w = 0.0
            if w > 0:
                self.grid.update(obs_w, rng_w, weight=w, anchor=False)
            self.last_obs_w = obs_w
        self.path.append(self.global_pose())
        return matched

    # ---------------- 視覺化 ----------------
    def render(self, scale=2, truth=None, truth_pose=None, truth_path=None):
        """俯視圖 BGR：x 朝上、y 朝左。truth 給模擬畫真實障礙物外框用。"""
        g, mp = self.grid, self.mp
        img = np.full((g.nx, g.ny, 3), 40, np.uint8)
        free = (g.lo < -0.5).all(axis=0)
        img[free] = (170, 170, 170)
        img[g.occupied(2)] = (0, 200, 230)
        img[g.occupied(3)] = (0, 140, 255)
        img[g.occupied(0)] = (200, 60, 20)
        img[g.occupied(1)] = (40, 40, 230)
        img = img[::-1, ::-1]   # 列：x 大在上；欄：y 大（左）在左
        img = cv2.resize(img, (g.ny * scale, g.nx * scale), interpolation=cv2.INTER_NEAREST)

        def to_px(x, y):
            r = (mp.x_max - x) / mp.res * scale
            c = (mp.y_max - y) / mp.res * scale
            return int(round(c)), int(round(r))

        ox, oy = self.origin_w
        for xl, col in ((1.5, (0, 160, 0)), (3.0, (0, 255, 0))):   # L/2 與終點線（用估計的前進距離畫）
            cv2.line(img, to_px(xl - ox, mp.y_max), to_px(xl - ox, mp.y_min), col, 1)
        if truth is not None:
            for poly, kind in truth:
                pts = np.array([to_px(px, py) for px, py in poly], np.int32)
                cv2.polylines(img, [pts], True, (255, 255, 255) if kind != 'hole' else (0, 255, 255), 1)
        if truth_path is not None and len(truth_path) > 1:
            cv2.polylines(img, [np.array([to_px(px, py) for px, py, _ in truth_path], np.int32)], False, (0, 255, 0), 1)
        if len(self.path) > 1:
            cv2.polylines(img, [np.array([to_px(px - ox, py - oy) for px, py, _ in self.path], np.int32)], False, (255, 0, 255), 1)

        def arrow(x, y, yaw, col):
            p0 = to_px(x, y)
            p1 = to_px(x + 0.15 * math.cos(yaw), y + 0.15 * math.sin(yaw))
            cv2.arrowedLine(img, p0, p1, col, 2, tipLength=0.4)

        if truth_pose is not None:
            arrow(*truth_pose, (0, 255, 0))
        arrow(self.loc.x, self.loc.y, self.loc.yaw, (255, 0, 255))
        return img

    def overlay(self, img_bgr, head_pan_tick, head_tilt_tick, imu_rpy_deg):
        """相機畫面疊上地面距離線（0.5/1.0/1.5/2.0 m）與左右 0.25 m 線，用來目視檢查投影。"""
        out = img_bgr.copy()
        pan, tilt = self.cam.head_angles(head_pan_tick, head_tilt_tick)
        R, t = camera_pose(self.cam, 0.0, 0.0, 0.0, imu_rpy_deg[0], imu_rpy_deg[1], pan, tilt)
        ys = np.linspace(-1.5, 1.5, 61)
        for d in (0.5, 1.0, 1.5, 2.0):
            P = np.stack([np.full_like(ys, d), ys, np.zeros_like(ys)], 1)
            uv, front = world_to_pixel(self.cam, R, t, P)
            pts = uv[front].astype(np.int32)
            if len(pts) > 1:
                cv2.polylines(out, [pts], False, (0, 255, 0), 1)
                cv2.putText(out, f"{d:.1f}", tuple(pts[len(pts) // 2] + [0, -2]),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.3, (0, 255, 0), 1)
        xs = np.linspace(0.15, 2.5, 48)
        for yl in (-0.25, 0.25):
            P = np.stack([xs, np.full_like(xs, yl), np.zeros_like(xs)], 1)
            uv, front = world_to_pixel(self.cam, R, t, P)
            pts = uv[front].astype(np.int32)
            if len(pts) > 1:
                cv2.polylines(out, [pts], False, (0, 160, 0), 1)
        return out
