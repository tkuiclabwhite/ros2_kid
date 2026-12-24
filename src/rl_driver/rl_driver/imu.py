"""IMU（/package/sensorpackage，tku_msgs/SensorPackage）→ 策略要的 角速度、重力方向（身體座標）。

SensorPackage 裡用到的欄位（Arduino IMU.ino 輸出）：
  quat_w/x/y/z   DMP 姿態四元數，相對於 Arduino 的歸零姿態
  acc_x/y/z      加速度計 [g]，感測器座標（靜止時 = 往上 1 g）
  gyr_x/y/z      陀螺儀 [deg/s]，感測器座標

座標：
  imu_axes = "+x,-y,-z" 表示 身體 x = +感測器 x、身體 y = −感測器 y、身體 z = −感測器 z（身體 = base_link，x 前 y 左 z 上）。
  → 身體向量 = M · 感測器向量。

重力方向（projected_gravity，身體座標，直立 ≈ [0, 0, −1]）的算法：
  1. 站姿靜止時「抓參考」：用加速度計平均出這時候的重力方向（感測器座標）g_c，並記下這時候的四元數 q_c。
  2. 之後每一步：g_感測器 = R(q)ᵀ · R(q_c) · g_c（四元數只用來算「從參考時刻到現在轉了多少」），再乘 M 轉到身體座標。
  為什麼不直接用加速度計：走路時機身在加速，加速度計量到的是「重力 + 加速度」，會讓策略以為身體在傾斜。
  為什麼不直接用四元數：它是相對 Arduino 歸零那一刻，不知道那時候身體歪不歪；靠第 1 步的加速度計補上。
  這樣不用另外對 Arduino 送歸零指令。
quat_convention："sensor_to_world"（v_世界 = R(q)·v_感測器）或 "world_to_sensor"；上機用 rl_check 驗證：
  靜止、把機器人往不同方向傾斜時，「四元數算的重力」要跟「加速度計算的重力」一致，不一致就是要換另一種。
"""

from __future__ import annotations

import collections
import math
import threading
import time

import numpy as np


def axes_matrix(spec: str) -> np.ndarray:
    """ "+x,-y,-z" → 3×3 M（身體 = M · 感測器）。"""
    parts = [s.strip().lower() for s in spec.split(",")]
    if len(parts) != 3:
        raise ValueError(f"imu_axes 格式要像 '+x,-y,-z'：{spec}")
    M = np.zeros((3, 3))
    for row, p in enumerate(parts):
        sign = -1.0 if p.startswith("-") else 1.0
        M[row, "xyz".index(p[-1])] = sign
    if abs(abs(np.linalg.det(M)) - 1.0) > 1e-9:
        raise ValueError(f"imu_axes 不是合法的座標對應：{spec}")
    return M


def trim_matrix(roll_deg: float, pitch_deg: float) -> np.ndarray:
    """IMU 安裝歪斜補償：身體座標再轉一個小角度（實機量到 IMU 裝歪時用）。"""
    r, p = math.radians(roll_deg), math.radians(pitch_deg)
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    return ry @ rx


def quat_to_R(w, x, y, z) -> np.ndarray:
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


class ImuProcessor:
    def __init__(self, axes: str = "+x,-y,-z", quat_convention: str = "sensor_to_world",
                 trim_deg=(0.0, 0.0), history_s: float = 2.0):
        self.M = trim_matrix(*trim_deg) @ axes_matrix(axes)
        if quat_convention not in ("sensor_to_world", "world_to_sensor"):
            raise ValueError("quat_convention 只能是 sensor_to_world 或 world_to_sensor")
        self.conv = quat_convention
        self._lock = threading.Lock()
        self.hist = collections.deque(maxlen=400)        # (t, quat(4), acc(3), gyr(3))
        self.history_s = history_s
        self.t_msg = None          # 最後一則訊息收到的時間
        self.t_fresh = None        # 最後一次「資料有變」的時間（Arduino 真的有新取樣）
        self._last_raw = None
        self.n_msg = 0
        self.n_fresh = 0
        self.ref = None            # (R_c, g_c 感測器座標)

    # ------------------------------------------------------------------ 收資料（ROS 回呼呼叫）
    def update(self, msg, t: float | None = None):
        t = time.monotonic() if t is None else t
        q = (msg.quat_w, msg.quat_x, msg.quat_y, msg.quat_z)
        acc = (msg.acc_x, msg.acc_y, msg.acc_z)
        gyr = (msg.gyr_x, msg.gyr_y, msg.gyr_z)
        raw = q + gyr
        with self._lock:
            self.n_msg += 1
            self.t_msg = t
            if raw != self._last_raw:              # 發布頻率可能比 IMU 取樣快，重複的資料不算新
                self._last_raw = raw
                self.n_fresh += 1
                self.t_fresh = t
                self.hist.append((t, np.array(q, float), np.array(acc, float), np.array(gyr, float)))

    # ------------------------------------------------------------------ 給控制迴圈
    def age(self, now: float | None = None) -> float:
        """距離上一筆「新」資料幾秒（沒有資料 = inf）。"""
        now = time.monotonic() if now is None else now
        with self._lock:
            return math.inf if self.t_fresh is None else now - self.t_fresh

    def latest(self):
        with self._lock:
            return self.hist[-1] if self.hist else None

    def _R(self, q):
        R = quat_to_R(*q)
        return R if self.conv == "sensor_to_world" else R.T

    def capture_reference(self, window_s: float = 0.5, max_acc_std: float = 0.03, g_override_body=None):
        """站姿靜止時呼叫：抓重力參考。g_override_body 給值時（例如模擬站姿的重力方向）就不用加速度計。
        回傳 (成功?, 訊息)。"""
        with self._lock:
            if not self.hist:
                return False, "沒有 IMU 資料"
            t_end = self.hist[-1][0]
            win = [h for h in self.hist if h[0] >= t_end - window_s]
        if len(win) < 3:
            return False, f"IMU 資料太少（{window_s} 秒內只有 {len(win)} 筆）"
        accs = np.array([h[2] for h in win])
        q_c = win[-1][1]
        if g_override_body is not None:
            g_c = self.M.T @ (np.asarray(g_override_body, float) / np.linalg.norm(g_override_body))
        else:
            if accs.std(axis=0).max() > max_acc_std:
                return False, f"機身在晃（加速度計標準差 {accs.std(axis=0).max():.3f} g），等靜止再抓"
            a = accs.mean(axis=0)
            if not 0.8 < np.linalg.norm(a) < 1.2:
                return False, f"加速度計大小 {np.linalg.norm(a):.2f} g 不合理"
            g_c = -a / np.linalg.norm(a)                    # 靜止時加速度計朝上 → 重力 = 反方向
        self.ref = (self._R(q_c), g_c)
        g_b = self.M @ g_c
        tilt = math.degrees(math.acos(np.clip(-g_b[2], -1, 1)))
        return True, f"重力參考 = [{g_b[0]:+.3f}, {g_b[1]:+.3f}, {g_b[2]:+.3f}]（傾斜 {tilt:.1f}°）"

    def gravity(self, sample=None) -> np.ndarray | None:
        """身體座標的重力方向（策略的 projected_gravity）；還沒抓參考 = None。"""
        if self.ref is None:
            return None
        s = sample or self.latest()
        if s is None:
            return None
        R_c, g_c = self.ref
        g_s = self._R(s[1]).T @ (R_c @ g_c)
        return self.M @ g_s

    def gravity_from_accel(self, sample=None) -> np.ndarray | None:
        """只用加速度計算的重力方向（只有靜止時才準，檢查 / 對照用）。"""
        s = sample or self.latest()
        if s is None:
            return None
        a = s[2]
        n = np.linalg.norm(a)
        return None if n < 1e-6 else self.M @ (-a / n)

    def gyro(self, sample=None) -> np.ndarray | None:
        """身體座標角速度 [rad/s]。"""
        s = sample or self.latest()
        return None if s is None else self.M @ (s[3] * math.pi / 180.0)

    def stats_and_reset(self):
        """回傳 (訊息數, 新資料數) 並歸零（算頻率用）。"""
        with self._lock:
            out = (self.n_msg, self.n_fresh)
            self.n_msg = self.n_fresh = 0
        return out


def tilt_deg(g) -> float:
    return math.degrees(math.acos(float(np.clip(-g[2], -1.0, 1.0))))


def roll_pitch_deg(g):
    """由重力方向算 roll / pitch [度]。roll 正 = 往右傾（左邊抬高），pitch 正 = 往前傾。跟 sim2sim 畫面上的定義一樣。"""
    roll = math.degrees(math.atan2(-g[1], -g[2]))
    pitch = math.degrees(math.asin(float(np.clip(g[0], -1.0, 1.0))))
    return roll, pitch
