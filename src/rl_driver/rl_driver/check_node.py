#!/usr/bin/env python3
"""rl_check：上機前的檢查工具。只訂閱 topic、什麼都不發布，不會讓馬達動。

    ros2 launch rl_driver rl_check.launch.py        # IMU（motionpackage switch）+ rl_driver_node + rl_check

（rl_driver_node 開機時扭力是關的；它的終端機每 5 秒會印 [loop] 讀寫時間，那是匯流排那一側的數字。）

每 0.5 秒刷新一次畫面（數字是最近 2 秒的統計）：
  ① /rl/joint_states：頻率、間隔（平均 / 最長 / 抖動）、缺關節的次數，以及 12 顆的角度
     → 通訊：ROS 這一側收到的關節資料穩不穩；零點 / 方向：用手轉關節看正負號
  ② IMU：訊息頻率、**實際新資料頻率**、新資料最長間隔、陀螺儀零偏與雜訊、加速度計大小，
     加速度計算的重力 vs 四元數算的重力（兩種四元數慣例都算）
     → IMU 頻率、座標軸、四元數慣例、站立時的傾斜
"""

from __future__ import annotations

import collections
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tku_msgs.msg import SensorPackage

from . import kid_policy_core as core
from .imu import ImuProcessor, roll_pitch_deg, tilt_deg

WIN = 2.0     # 統計視窗 [s]


def angle_between(a, b) -> float:
    if a is None or b is None:
        return float("nan")
    c = float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


class RLCheckNode(Node):
    def __init__(self):
        super().__init__("rl_check")
        self.declare_parameter("imu_axes", "+x,-y,-z")
        self.declare_parameter("imu_trim_deg", [0.0, 0.0])
        axes = self.get_parameter("imu_axes").value
        trim = tuple(self.get_parameter("imu_trim_deg").value)
        self.imu_a = ImuProcessor(axes, "sensor_to_world", trim)      # 兩種四元數慣例都算，看哪個跟加速度計一致
        self.imu_b = ImuProcessor(axes, "world_to_sensor", trim)
        self.idx = {n: i for i, n in enumerate(core.LEG_JOINTS)}
        self.q = np.full(12, np.nan)
        self.js_t = collections.deque(maxlen=1000)          # (收到時間, 關節數)
        self.imu_t = collections.deque(maxlen=1000)         # 每則 IMU 訊息收到的時間
        self.ref_done = False
        self.create_subscription(JointState, "/rl/joint_states", self._js_cb, 10)
        self.create_subscription(SensorPackage, "/package/sensorpackage", self._imu_cb, 20)
        self.create_timer(0.5, self._print)

    def _js_cb(self, msg):
        self.js_t.append((time.monotonic(), len(msg.name)))
        for n, p in zip(msg.name, msg.position):
            i = self.idx.get(n)
            if i is not None:
                self.q[i] = p

    def _imu_cb(self, msg):
        t = time.monotonic()
        self.imu_t.append(t)
        self.imu_a.update(msg, t)
        self.imu_b.update(msg, t)
        if not self.ref_done:
            ok_a, _ = self.imu_a.capture_reference()
            ok_b, _ = self.imu_b.capture_reference()
            self.ref_done = ok_a and ok_b

    def _print(self):
        now = time.monotonic()
        L = ["\033[2J\033[H=== rl_check（只讀）  Ctrl+C 結束 ===", ""]
        # ① 關節
        js = [(t, n) for t, n in self.js_t if t >= now - WIN]
        if len(js) >= 2:
            ts = np.array([t for t, _ in js])
            dt = np.diff(ts) * 1000
            miss = sum(1 for _, n in js if n < 12)
            L.append(f"① /rl/joint_states：{len(js) / WIN:.1f} Hz（要 50）｜間隔 平均 {dt.mean():.1f} / 最長 {dt.max():.1f} ms"
                     f"、抖動 σ {dt.std():.1f} ms｜缺關節 {miss} 則")
        else:
            L.append("① ❌ 收不到 /rl/joint_states（rl_driver_node 有開嗎？）")
        names = list(core.STANCES)
        L.append(f"   {'關節':22s} {'角度[°]':>8} " + " ".join(f"{'站姿 ' + n + '[°]':>12}" for n in names)
                 + "   （腿自然打直 = 全部 0；用手轉關節看正負號）")
        legs = [core.leg_array(core.STANCES[n]["pos"]) for n in names]
        for k, name in enumerate(core.LEG_JOINTS):
            d = math.degrees(self.q[k]) if not np.isnan(self.q[k]) else float("nan")
            L.append(f"   {name:22s} {d:8.1f} " + " ".join(f"{math.degrees(v[k]):12.1f}" for v in legs))
        # ② IMU
        L += ["", "② IMU（身體座標：x 前、y 左、z 上；直立靜止時重力 ≈ [0, 0, −1]）"]
        msgs = [t for t in self.imu_t if t >= now - WIN]
        with self.imu_a._lock:
            fresh = [h for h in self.imu_a.hist if h[0] >= now - WIN]
        if not msgs:
            L.append("   ❌ 收不到 /package/sensorpackage（IMU 節點有開嗎？Arduino 有插嗎？）")
        else:
            gap = np.diff([h[0] for h in fresh]).max() * 1000 if len(fresh) >= 2 else float("nan")
            L.append(f"   訊息 {len(msgs) / WIN:.0f} Hz｜實際新資料 {len(fresh) / WIN:.0f} Hz（策略 50 Hz）｜新資料最長間隔 {gap:.0f} ms")
            if fresh:
                gyr = np.array([np.degrees(self.imu_a.M @ (h[3] * math.pi / 180)) for h in fresh])
                acc_n = np.array([np.linalg.norm(h[2]) for h in fresh])
                L.append(f"   陀螺儀 [°/s] 平均 x {gyr[:, 0].mean():+5.2f} y {gyr[:, 1].mean():+5.2f} z {gyr[:, 2].mean():+5.2f}"
                         f"｜雜訊 σ {gyr.std(axis=0).max():.2f}（靜止時平均 = 零偏，越接近 0 越好）")
                L.append(f"   加速度計大小 {acc_n.mean():.3f} g（靜止應 ≈ 1.000）、σ {acc_n.std():.3f} g")
            s = self.imu_a.latest()
            ga = self.imu_a.gravity_from_accel(s)
            r_, p_ = roll_pitch_deg(ga)
            L.append(f"   加速度計算的重力 [{ga[0]:+.3f} {ga[1]:+.3f} {ga[2]:+.3f}]  傾斜 {tilt_deg(ga):4.1f}°"
                     f"（roll {r_:+5.1f}° 右傾為正、pitch {p_:+5.1f}° 前傾為正）")
            if self.ref_done:
                gq_a, gq_b = self.imu_a.gravity(s), self.imu_b.gravity(s)
                L.append(f"   四元數算的重力 sensor_to_world [{gq_a[0]:+.3f} {gq_a[1]:+.3f} {gq_a[2]:+.3f}]"
                         f"  跟加速度計差 {angle_between(ga, gq_a):4.1f}°")
                L.append(f"   四元數算的重力 world_to_sensor [{gq_b[0]:+.3f} {gq_b[1]:+.3f} {gq_b[2]:+.3f}]"
                         f"  跟加速度計差 {angle_between(ga, gq_b):4.1f}°")
                L.append("   → 靜止時把機器人傾斜 10~20°，差比較小的那個就是正確的 quat_convention")
            else:
                L.append("   （等機器人靜止，抓四元數參考中…）")
            g_now = np.degrees(self.imu_a.gyro(s))
            L.append(f"   角速度 [°/s] x {g_now[0]:+6.1f}  y {g_now[1]:+6.1f}  z {g_now[2]:+6.1f}"
                     "（往前傾 → y 正、往右傾 → x 正、往左轉 → z 正）")
        print("\n".join(L), flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = RLCheckNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
