"""每一圈存一列 csv（背景執行緒寫檔，不拖慢控制迴圈）。之後拿來跟 MuJoCo 比對、算延遲。"""

from __future__ import annotations

import csv
import os
import queue
import threading
import time

from . import kid_policy_core as core

J = core.LEG_JOINTS


def header(obs_dim: int = 47):
    h = ["t", "state", "mode", "phase", "cmd_vx", "cmd_wz", "loop_ms", "read_ms", "infer_ms", "write_ms",
         "period_ms", "imu_age_ms", "joint_age_ms", "tilt", "roll", "pitch",
         "grav_x", "grav_y", "grav_z", "gyro_x", "gyro_y", "gyro_z", "volt"]
    h += [f"q_{j}" for j in J] + [f"dq_{j}" for j in J] + [f"act_{j}" for j in J] + [f"goal_{j}" for j in J]
    h += [f"obs_{i}" for i in range(obs_dim)] + ["lift_cm"]
    return h


def _f(v, fmt="{:.5f}"):
    return "" if v is None else fmt.format(v)


def _vec(v, n):
    return [""] * n if v is None else [f"{x:.5f}" for x in v]


class RunLogger:
    def __init__(self, folder: str, obs_dim: int = 47):
        self.obs_dim = obs_dim
        self.folder = os.path.expanduser(folder)
        os.makedirs(self.folder, exist_ok=True)
        self.path = os.path.join(self.folder, time.strftime("rl_%Y%m%d_%H%M%S.csv"))
        self.q = queue.Queue(maxsize=5000)
        self._stop = threading.Event()
        self.dropped = 0
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def add(self, L: dict, timing: dict, volt=None):
        row = [f"{L['t']:.4f}", L["state"], L["mode"], f"{L['phase']:.3f}", f"{L['vx']:.3f}", f"{L['wz']:.3f}",
               _f(timing.get("loop"), "{:.2f}"), _f(timing.get("read"), "{:.2f}"), _f(timing.get("infer"), "{:.2f}"),
               _f(timing.get("write"), "{:.2f}"), _f(timing.get("period"), "{:.2f}"),
               _f(L["imu_age"] * 1000 if L["imu_age"] != float("inf") else None, "{:.1f}"),
               _f(L["joint_age"] * 1000, "{:.1f}"), _f(L["tilt"], "{:.2f}"), _f(L["roll"], "{:.2f}"),
               _f(L["pitch"], "{:.2f}")]
        row += _vec(L["grav"], 3) + _vec(L["gyro"], 3) + [_f(volt, "{:.1f}")]
        row += _vec(L["q"], 12) + _vec(L["dq"], 12) + _vec(L["action"], 12) + _vec(L["goal"], 12) + _vec(L["obs"], self.obs_dim)
        row += [_f(L.get("lift_cm"), "{:.2f}")]
        try:
            self.q.put_nowait(row)
        except queue.Full:
            self.dropped += 1

    def _run(self):
        with open(self.path, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(header(self.obs_dim))
            n = 0
            while not (self._stop.is_set() and self.q.empty()):
                try:
                    w.writerow(self.q.get(timeout=0.2))
                    n += 1
                    if n % 50 == 0:
                        fh.flush()
                except queue.Empty:
                    fh.flush()

    def close(self):
        self._stop.set()
        self.th.join(timeout=2.0)
