#!/usr/bin/env python3
# coding=utf-8
"""obsmap 幾何：相機模型、頭部/身體姿態、像素投影到地面（不依賴 ROS）。

座標約定
  世界 W：原點 = 起點地面，x 朝終點線，y 朝左，z 朝上（單位 m）。
  身體 B：原點 = 機器人正下方地面，x 朝前，y 朝左，z 朝上。
  相機光學座標：x 往右、y 往下、z 往前（OpenCV）。
  影像：320x240，左上角 (0,0)，u 往右、v 往下。

頭部馬達刻度（XM430，4096 格/圈，2048 = 正前方）
  pan  (ID 22)：pan_sign=+1 時刻度 > 2048 = 往左看。
  tilt (ID 23)：tilt_sign=+1 時刻度 < 2048 = 往下看（obs.py 的 HEAD_HEIGHT=1450 是低頭）。
  這兩個方向還沒在實機上確認，確認後改 CamParams 的 sign 就好。
"""
import math
from dataclasses import dataclass

import numpy as np

TICK_RAD = 2.0 * math.pi / 4096.0


@dataclass
class CamParams:
    width: int = 320
    height: int = 240
    # 內參：2026-12-18 OBS-02 棋盤格（t02_checker，155 張，rms 0.90 px，兩半交叉 fx 271/271）在 320x240 標定。
    # 舊值（camera_info.yaml × 0.5）fx 219.39 fy 218.65 cx 152.80 cy 121.87、無畸變 → 焦距少 24%。
    fx: float = 271.3
    fy: float = 269.6
    cx: float = 155.6
    cy: float = 122.5
    dist: tuple = (0.107, -0.174, 0.0, 0.0, 0.0)
    zoom: float = 1.0                       # image.py 的數位縮放（中心裁切再放大）
    # 外參：2026-12-19 用 OBS-02 B 輪（站姿 201，tilt 1450/1550/1650 距離線 6 點 + 平視鏡頭離地 52 cm）擬合，
    # 0.5~1.6 m 殘差 rms 2.1 cm。tilt_offset 在 neck_x -0.10~+0.04 都穩定在 -5.5°（可能是 IMU 裝歪，靜止 pitch 讀 -12.6）。
    # 原點 = 兩腳踝軸（馬達 14/20）中點正下方；腳尖在原點前 5 cm。舊值 neck_x 0、neck_z 0.48、tilt_offset 0。
    # 2026-12-21 加 OBS-05（IMU 對零點後 D 輪 6 點 + 靜止藍牆 3 點）一起重擬合：兩天差約 10%，取折衷，15 點 rms 5.6 cm。
    neck_x: float = -0.04     # tilt 軸在身體中心前方多少 m
    neck_z: float = 0.510     # tilt 軸離地高度 m
    cam_fwd: float = 0.04     # 相機在頭部座標系往前偏移 m
    cam_up: float = 0.03      # 相機在頭部座標系往上偏移 m
    pan_sign: float = 1.0
    tilt_sign: float = 1.0
    pan_offset_deg: float = 0.0
    tilt_offset_deg: float = -6.25
    # IMU 讀值（度）乘上 sign 之後：pitch 正 = 低頭（往前傾）、roll 正 = 往右傾。
    # 2026-12-18 實機（.58）：往前低頭 pitch 變負、左邊往下 roll 變負、左轉 yaw 變大 → pitch sign = -1
    use_imu_tilt: bool = True
    imu_pitch_sign: float = -1.0
    imu_roll_sign: float = 1.0
    ignore_bottom_rows: int = 0   # 低頭時畫面底部若拍到自己的腳，略過幾列

    def head_angles(self, pan_tick, tilt_tick):
        """馬達刻度 → (pan, tilt) 弧度；pan 正 = 往左，tilt 正 = 往下。"""
        pan = self.pan_sign * (pan_tick - 2048.0) * TICK_RAD + math.radians(self.pan_offset_deg)
        tilt = self.tilt_sign * (2048.0 - tilt_tick) * TICK_RAD + math.radians(self.tilt_offset_deg)
        return pan, tilt

    def effective_K(self):
        """考慮數位縮放後的內參。"""
        z = max(1.0, float(self.zoom))
        w2, h2 = self.width / 2.0, self.height / 2.0
        return (self.fx * z, self.fy * z, (self.cx - w2) * z + w2, (self.cy - h2) * z + h2)


def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


# 光學座標 → 頭部座標（頭部 x 前、y 左、z 上）
R_HEAD_OPT = np.array([[0.0, 0.0, 1.0],
                       [-1.0, 0.0, 0.0],
                       [0.0, -1.0, 0.0]])


def camera_pose(p: CamParams, x, y, yaw, roll_deg, pitch_deg, pan, tilt, z_bob=0.0):
    """回傳 (R_wc, t_wc)：光學座標向量 → 世界座標，相機位置。

    yaw 弧度（世界座標）；roll/pitch 為 IMU 讀值（度）；pan/tilt 弧度。
    身體傾斜以腳底為支點近似。
    """
    if p.use_imu_tilt:
        roll = math.radians(p.imu_roll_sign * roll_deg)
        pitch = math.radians(p.imu_pitch_sign * pitch_deg)
    else:
        roll = pitch = 0.0
    # Ry(+) 讓 x 往 -z 轉 = 低頭；Rx(+) 讓 y(左) 往上 = 往右傾
    R_wb = Rz(yaw) @ Ry(pitch) @ Rx(roll)
    neck = np.array([x, y, 0.0]) + R_wb @ np.array([p.neck_x, 0.0, p.neck_z + z_bob])
    R_wh = R_wb @ Rz(pan) @ Ry(tilt)
    t_wc = neck + R_wh @ np.array([p.cam_fwd, 0.0, p.cam_up])
    return R_wh @ R_HEAD_OPT, t_wc


class RayTable:
    """每個像素的光學座標射線方向（z=1），內參或縮放改變時重算。"""

    def __init__(self, p: CamParams):
        self.p = p
        self._key = None
        self.rays = None
        self.update()

    def update(self):
        p = self.p
        key = (p.fx, p.fy, p.cx, p.cy, tuple(p.dist), p.zoom, p.width, p.height)
        if key == self._key:
            return
        self._key = key
        fx, fy, cx, cy = p.effective_K()
        u, v = np.meshgrid(np.arange(p.width, dtype=np.float64) + 0.0,
                           np.arange(p.height, dtype=np.float64) + 0.0)
        if any(abs(d) > 0 for d in p.dist):
            import cv2
            K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
            pts = np.stack([u.ravel(), v.ravel()], 1).reshape(-1, 1, 2)
            und = cv2.undistortPoints(pts, K, np.array(p.dist, dtype=np.float64)).reshape(-1, 2)
            xn = und[:, 0].reshape(u.shape)
            yn = und[:, 1].reshape(u.shape)
        else:
            xn = (u - cx) / fx
            yn = (v - cy) / fy
        self.rays = np.stack([xn, yn, np.ones_like(xn)], axis=-1)  # (H, W, 3)


def project_to_plane(R_wc, t_wc, rays_opt, z_plane):
    """rays_opt (N,3) 光學座標射線 → 與 z=z_plane 平面交點 (N,2) 世界座標、是否有效、水平距離。"""
    d = rays_opt @ R_wc.T
    dz = d[:, 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        s = (z_plane - t_wc[2]) / dz
    valid = (dz < -1e-4) & (s > 0) if t_wc[2] > z_plane else (dz > 1e-4) & (s > 0)
    pts = t_wc[None, :2] + d[:, :2] * s[:, None]
    rng = np.hypot(pts[:, 0] - t_wc[0], pts[:, 1] - t_wc[1])
    pts[~valid] = np.nan
    return pts, valid, rng


def world_to_pixel(p: CamParams, R_wc, t_wc, pts_w):
    """世界座標點 (N,3) → 像素 (N,2)、是否在相機前方（含畸變，給畫除錯線用）。"""
    fx, fy, cx, cy = p.effective_K()
    pc = (pts_w - t_wc[None, :]) @ R_wc  # 世界 → 光學
    front = pc[:, 2] > 1e-3
    with np.errstate(divide='ignore', invalid='ignore'):
        xn = pc[:, 0] / pc[:, 2]
        yn = pc[:, 1] / pc[:, 2]
    k1, k2, p1, p2, k3 = (list(p.dist) + [0.0] * 5)[:5]
    if any(abs(d) > 0 for d in (k1, k2, p1, p2, k3)):
        r2 = xn * xn + yn * yn
        rad = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
        xd = xn * rad + 2 * p1 * xn * yn + p2 * (r2 + 2 * xn * xn)
        yd = yn * rad + p1 * (r2 + 2 * yn * yn) + 2 * p2 * xn * yn
        xn, yn = xd, yd
    return np.stack([fx * xn + cx, fy * yn + cy], 1), front
