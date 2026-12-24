"""離線測試：把 rl_driver 的策略層（controller.py + imu.py）接到 MuJoCo 當「假硬體」。

假硬體做的事跟真機一樣：
  馬達  照 rl_driver_node.py 的 LEG_JOINTS（零點 / 方向）換成刻度（整數量化）、速度換成 0.229 rpm 單位再換回來；
        目標角度 → 刻度 → 換回角度 → 經過指令延遲 → MuJoCo 的 BAM 馬達
  IMU   照 imu_axes 轉到感測器座標：四元數（相對開機那一刻，跟 Arduino 一樣）、加速度 [g]、角速度 [deg/s]，
        而且只以 imu_hz 的頻率更新（Arduino DMP 目前是 20 Hz），中間重複發同一筆
所以這支測的是：狀態機、刻度 ↔ 角度換算、IMU 座標與重力算法、指令整理，全部串起來能不能走。
12/14：MuJoCo 用 --scenario ideal（假硬體的量化 / IMU / 延遲由這支自己加）；髖 yaw 的 BAM（XM430，v6.4 起）每步也要更新
       （以前只更新腿的 BAM，髖 yaw 沒出力，v6.4 以後的模型會一直轉）；指令腳本加上平移 vy、後退、慢速、組合；
       段落結果改成「前後 / 左右 / 轉了」（以段落開始時的朝向為準）

執行（PC 上，用 ~/bam 的環境；需要 ~/IsaacLab/sim2sim）：
    ~/bam/.venv/bin/python test_offline/sim_hw_test.py
    ~/bam/.venv/bin/python test_offline/sim_hw_test.py --imu_hz 50 --sim2sim ~/IsaacLab/sim2sim
"""

from __future__ import annotations

import argparse
import contextlib
import io
import math
import os
import sys
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from rl_driver import kid_policy_core as core  # noqa: E402
from rl_driver.controller import FAULT, RLController  # noqa: E402
from rl_driver.imu import ImuProcessor, axes_matrix, quat_to_R  # noqa: E402
from rl_driver.robot_config import JointLimits  # noqa: E402

TICKS_PER_RAD = 4096.0 / (2.0 * math.pi)
VEL_UNIT = 0.229 * 2.0 * math.pi / 60.0


def driver_table():
    """從 rl_driver_node.py 讀 LEG_JOINTS（不 import，免得需要 rclpy / dynamixel_sdk）。"""
    import ast  # noqa: PLC0415
    src = open(os.path.join(os.path.dirname(HERE), "rl_driver", "rl_driver_node.py"), encoding="utf-8").read()
    for node in ast.walk(ast.parse(src)):
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == "LEG_JOINTS":
            table = ast.literal_eval(node.value)
            ids = sorted(table)
            names = [table[i][0] for i in ids]
            assert names == list(core.LEG_JOINTS), "driver 的關節順序跟 kid_policy_core 不一樣"
            return (np.array([table[i][1] for i in ids], float), np.array([table[i][2] for i in ids], float))
    raise RuntimeError("rl_driver_node.py 裡找不到 LEG_JOINTS")


def R_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return w, x, y, z


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim2sim", default=os.path.expanduser("~/IsaacLab/sim2sim"))
    ap.add_argument("--policy", default=None, help="預設 = rl_driver/models/v6_10_model_35485.onnx")
    ap.add_argument("--imu_hz", type=float, default=20.0)
    ap.add_argument("--imu_latency_ms", type=float, default=10.0, help="IMU 取樣到節點收到的延遲")
    ap.add_argument("--delay_ms", type=float, default=10.0, help="寫入目標到馬達開始追的額外延遲")
    ap.add_argument("--imu_axes", default="+x,-y,-z")
    ap.add_argument("--quat_convention", default="sensor_to_world")
    ap.add_argument("--zero_offset_deg", type=float, default=0.0)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()

    sys.path.insert(0, a.sim2sim)
    import mujoco  # noqa: PLC0415

    import sim2sim_mujoco as S  # noqa: PLC0415
    policy = a.policy or os.path.join(os.path.dirname(HERE), "models", "v6_10_model_35485.onnx")
    with contextlib.redirect_stdout(io.StringIO()):
        sargs = S.parse_args(["--headless", "--policy", policy, "--scenario", "ideal"])
        sim = S.KidSim(sargs)
    jm = JointLimits()
    ZERO, DIR = driver_table()
    M = axes_matrix(a.imu_axes)
    rng = np.random.default_rng(a.seed)
    zero_err = np.radians(a.zero_offset_deg) * rng.uniform(-1, 1, 12)     # 真機零點誤差（模擬用）

    logs = []
    ctrl = RLController(policy, jm, dict(gravity_ref="accel"), log=lambda s: logs.append(s))
    imu = ImuProcessor(a.imu_axes, a.quat_convention)

    # 假 IMU 的狀態
    R_sens0 = None
    imu_period = 1.0 / a.imu_hz
    t_next_sample = 0.0
    pending = []                 # (送達時間, msg)
    v_prev = sim.d.qvel[0:3].copy()
    acc_w = np.zeros(3)

    def imu_sample(t):
        nonlocal R_sens0
        R_bw = quat_to_R(*sim.d.sensor("imu_quat").data)               # 身體（IMU site）→ 世界
        R_sw = R_bw @ M                                               # 感測器 → 世界（身體 = M·感測器）
        if R_sens0 is None:
            R_sens0 = R_sw.copy()
        R_rel = R_sens0.T @ R_sw                                      # Arduino：相對開機那一刻
        if a.quat_convention == "world_to_sensor":
            R_rel = R_rel.T
        qw, qx, qy, qz = R_to_quat(R_rel)
        w_b = sim.d.sensor("imu_gyro").data.copy()                    # 身體座標角速度
        f_w = acc_w + np.array([0, 0, 9.81])                          # 比力 = a − g
        acc_s = M.T @ (R_bw.T @ f_w) / 9.81
        gyr_s = np.degrees(M.T @ w_b)
        return types.SimpleNamespace(quat_w=qw, quat_x=qx, quat_y=qy, quat_z=qz,
                                     acc_x=acc_s[0], acc_y=acc_s[1], acc_z=acc_s[2],
                                     gyr_x=gyr_s[0], gyr_y=gyr_s[1], gyr_z=gyr_s[2])

    def bus_read():
        q_true = sim.d.qpos[sim.leg_q].copy()
        dq_true = sim.d.qvel[sim.leg_v].copy()
        ticks = np.rint(ZERO + DIR * (q_true + zero_err) * TICKS_PER_RAD)
        vraw = np.rint(DIR * dq_true / VEL_UNIT)
        q = DIR * (ticks - ZERO) / TICKS_PER_RAD                       # driver 裡的換算（tick_to_rad）
        dq = DIR * vraw * VEL_UNIT
        return q, dq

    # 腳本：(時間, 動作)
    # ("cmd", vx, wz, vy)
    script = [(0.2, "enable"), (5.0, "go"), (7.0, ("cmd", 0.05, 0.0, 0.0)), (12.0, ("cmd", 0.20, 0.0, 0.0)),
              (17.0, ("cmd", 0.0, 0.0, 0.05)), (22.0, ("cmd", 0.0, 0.0, -0.10)), (27.0, ("cmd", 0.0, 0.30, 0.0)),
              (32.0, ("cmd", -0.20, 0.0, 0.0)), (37.0, ("cmd", 0.15, 0.10, 0.05)), (42.0, ("cmd", 0.0, 0.0, 0.0)),
              (44.0, "stop"), (48.0, "disable")]
    T_END = 49.0
    n_delay = int(round(a.delay_ms / 1000 / S.PHYS_DT))
    queue = []
    applied = ctrl.default_leg.copy()
    goal = ctrl.default_leg.copy()
    torque = False
    t = 0.0
    k = 0
    seg_marks = {}
    fell = False
    print(f"IMU {a.imu_hz:.0f} Hz（延遲 {a.imu_latency_ms:.0f} ms）、指令延遲 {a.delay_ms:.0f} ms、"
          f"imu_axes {a.imu_axes}、{a.quat_convention}、零點誤差 ±{a.zero_offset_deg}°")
    while t < T_END:
        for ts, act in script:
            if abs(t - ts) < 1e-6 or (ts <= t < ts + core.STEP_DT - 1e-9):
                if act == "enable":
                    ctrl.request_enable(True)
                elif act == "go":
                    ctrl.request_go(True)
                elif act == "stop":
                    ctrl.request_go(False)
                elif act == "disable":
                    ctrl.request_enable(False)
                else:
                    seg_marks[ts] = (act, sim.d.qpos[0:2].copy(), sim.yaw())
                if act in ("enable", "go", "stop", "disable"):
                    seg_marks[ts] = (act, sim.d.qpos[0:2].copy(), sim.yaw())
        # 指令要持續發（cmd_timeout 0.5 s）
        cmds = [c for ts, c in script if isinstance(c, tuple) and ts <= t]
        if cmds:
            ctrl.set_cmd(cmds[-1][1], cmds[-1][2], t, vy=cmds[-1][3])
        # IMU 送達
        for item in [p for p in pending if p[0] <= t]:
            imu.update(item[1], item[0])
        pending = [p for p in pending if p[0] > t]
        q, dq = bus_read()
        out = ctrl.tick(t, q, dq, 0.0, imu)
        for act in out["actions"]:
            torque = act == "torque_on"
        if out["goal"] is not None:
            ticks = np.clip(np.rint(ZERO + DIR * out["goal"] * TICKS_PER_RAD), 0, 4095)   # driver 的 rad_to_tick
            goal = DIR * (ticks - ZERO) / TICKS_PER_RAD - zero_err                          # 馬達實際轉到的角度
        queue.append((k * S.DECIM + n_delay, goal.copy()))
        for i in range(S.DECIM):
            ks = k * S.DECIM + i
            arrived = [g for (ka, g) in queue if ka <= ks]
            if arrived:
                applied = arrived[-1]
                queue = [(ka, g) for (ka, g) in queue if ka > ks]
            # 扭力關的時候（IDLE）假裝有人扶著：維持站姿
            sim.apply_target(applied + zero_err if torque else ctrl.default_leg)
            if sim.ctrl is not None:
                sim.ctrl.update()
            if getattr(sim, "ctrl_hip", None) is not None:      # v6.4 起髖 yaw 也是 BAM（XM430），要一起更新
                sim.ctrl_hip.update()
            mujoco.mj_step(sim.m, sim.d)
            ts_now = t + (i + 1) * S.PHYS_DT
            if ts_now >= t_next_sample - 1e-9:
                v = sim.d.qvel[0:3].copy()                            # 加速度 = 這個取樣週期的平均（像 IMU 的低通濾波）
                acc_w = (v - v_prev) / imu_period
                v_prev = v
                pending.append((ts_now + a.imu_latency_ms / 1000, imu_sample(ts_now)))
                t_next_sample += imu_period
        k += 1
        t = k * core.STEP_DT
        if sim.fallen():
            fell = True
            print(f"❌ 第 {t:.1f} 秒跌倒（狀態 {ctrl.state}）")
            break
        if ctrl.state == FAULT:
            print(f"❌ 第 {t:.1f} 秒進入 FAULT：{ctrl.reason}")
            break

    for s in logs:
        print("  " + s)
    marks = sorted(seg_marks.items())
    print("\n段落                       前後[m]  左右[m]  轉了[°]   （以段落開始時的朝向為準，正 = 前 / 左）")
    for (ts, (act, p0, y0)), nxt in zip(marks, marks[1:] + [(t, (None, sim.d.qpos[0:2].copy(), sim.yaw()))]):
        p1, y1 = nxt[1][1], nxt[1][2]
        name = act if isinstance(act, str) else f"vx {act[1]:+.2f} vy {act[3]:+.2f} wz {act[2]:+.2f}"
        d = p1 - p0
        fwd = d[0] * math.cos(y0) + d[1] * math.sin(y0)
        lat = -d[0] * math.sin(y0) + d[1] * math.cos(y0)
        print(f"{ts:5.1f}s {name:26s} {fwd:+6.2f}   {lat:+6.2f}   {math.degrees(core.wrap_to_pi(y1 - y0)):+7.1f}")
    print("\n結果：" + ("跌倒" if fell else ("FAULT" if ctrl.state == FAULT else f"OK（最後狀態 {ctrl.state}）")))


if __name__ == "__main__":
    main()
