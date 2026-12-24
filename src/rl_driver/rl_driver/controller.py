"""RL 控制器本體：狀態機 + 策略 + 安全檢查。不碰 ROS、不碰硬體，所以可以拿 MuJoCo 當假硬體離線測。

狀態：
  IDLE      扭力關，什麼都不送。                        等 enable
  RAMP      從目前姿勢平滑移到站姿（策略的 default_leg）。做完 → STAND
  STAND     夾住站姿；靜止 settle_s 秒後抓 IMU 重力參考。等 go（而且重力參考抓好、IMU 有資料）
  POLICY    每 20 ms：觀測 → 策略 → 目標角度。           go 取消 → STOPPING
  STOPPING  指令歸 0，等策略自己切回站立模式（最多 stop_timeout_s 秒）→ RAMP 回站姿 → STAND
  FAULT     安全檢查觸發：目標凍結在觸發當下的角度（不再出力追任何東西）。只能 enable=False 解除

任何狀態收到 enable=False → 關扭力 → IDLE（⚠️ 機器人會軟掉，要有人扶或吊著）。

安全檢查：
  馬達讀不到超過 joint_timeout_s → FAULT（POLICY / STOPPING）；RAMP 時放寬到 joint_timeout_ramp_s
  STAND 時資料中斷不進 FAULT：腿本來就停在站姿（driver 會維持最後的目標），只記一筆警告、恢復前不能進 POLICY
  （12/09 實測：站姿時 rl_policy 行程整個停了 328 ms，關節和 IMU 同時斷，原本會直接 FAULT）
  IMU 沒有新資料超過 imu_timeout_s → FAULT（POLICY）；STAND 時只是不能進 POLICY
  傾斜超過 max_tilt_deg → FAULT（STAND / POLICY，有重力參考之後）
  策略輸出有 NaN → FAULT
  每個目標角度都夾在 URDF 關節範圍內；POLICY 時每步變化最多 max_step_policy（只防程式錯誤，正常走路約 0.37 rad）
"""

from __future__ import annotations

import math

import numpy as np

from . import kid_policy_core as core
from .imu import ImuProcessor, roll_pitch_deg, tilt_deg

IDLE, RAMP, STAND, POLICY, STOPPING, FAULT = "IDLE", "RAMP", "STAND", "POLICY", "STOPPING", "FAULT"

DEFAULTS = dict(
    ramp_s=3.0,               # IDLE → 站姿 的時間
    ramp_back_s=1.0,          # 走完 → 站姿 的時間
    settle_s=1.0,             # 站好後等幾秒才抓重力參考
    policy_blend_s=0.5,       # 進 POLICY 的前幾秒，動作幅度從 0 慢慢加到全幅
    stop_timeout_s=2.0,
    joint_timeout_s=0.1,
    joint_timeout_ramp_s=0.5,
    imu_timeout_s=0.15,
    max_tilt_deg=35.0,
    max_step_policy=0.6,
    cmd_timeout_s=0.5,        # 超過這麼久沒收到速度指令 → 指令歸 0
    # 下面 5 個只給 v6.3 以前的模型用；v6.4 以後的指令範圍固定在 kid_policy_core.CMD_SPEC（跟訓練一樣，見 cmd_range）
    walk_vx_min=0.10, walk_vx_max=0.25,
    turn_wz_min=0.15, turn_wz_max=0.30,
    allow_walk_turn=False,    # False = 走路只能直走（wz 一律 0），跟目前 sim2sim 一樣
    gravity_ref="accel",      # accel = 站姿時用加速度計量；sim = 用模擬站姿的重力方向
    ref_acc_std_max=0.05,     # 抓重力參考時，加速度計標準差要小於這個 [g]（太大代表機身在晃）
    sim_stand_gravity=(0.0, 0.0, 0.0),   # gravity_ref = sim 時用；全 0 = 依模型自動（v6.2 正直、v6.3 前傾 8.7°）
    lift_height_cm=3.0,       # 抬腳高度指令 [cm]（v6.3 以後的模型才有，夾在 2~5 cm）
    stance="auto",            # 12/11：站姿版本 auto（onnx 標記 → 維度）/ v6.2 / v6.3 / v6.4
    cmd_range="auto",         # 12/14：速度指令範圍 auto（onnx 的訓練資料夾名稱 → 站姿版本）/ v6.4 / v6.10
    cmd_limit=(0.0, 0.0, 0.0),  # 12/14：vx / vy / wz 的上限（±）；0 = 用訓練範圍的最大值；可以設得比訓練範圍大，實機測試用
                                #   執行中可以用 /rl/params 改（網頁 Parameter），夾在 CMD_HARD_LIMIT 以內
)

# 12/14：指令上限能設到多大（防打錯字的安全網）；vx / vy / wz
CMD_HARD_LIMIT = (0.50, 0.30, 0.80)


def smoothstep(x: float) -> float:
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


class RLController:
    def __init__(self, policy_path: str, joint_map, params: dict | None = None, log=print):
        self.p = dict(DEFAULTS, **(params or {}))
        self.jm = joint_map
        self.log = log
        self.policy = core.KidPolicy(policy_path, lift_height=self.p["lift_height_cm"] / 100.0, stance=self.p["stance"],
                                     cmd_range=self.p["cmd_range"])
        self.default_leg = self.policy.default_leg.astype(np.float64)
        if not any(self.p["sim_stand_gravity"]):
            self.p["sim_stand_gravity"] = self.policy.stand_gravity
        self.log(f"策略 {self.policy.version}：觀測 {self.policy.obs_dim} 維、站姿 {self.policy.stance}（{self.policy.stance_source}）"
                 + (f"、抬腳高度 {self.policy.lift_height * 100:.1f} cm" if self.policy.has_lift else ""))
        sp = self.train_cmd_spec()
        self.set_cmd_limit(self.p["cmd_limit"])
        if sp is not None:
            self.log(f"速度指令範圍 {self.policy.cmd_range}（{self.policy.cmd_range_source}）："
                     + "、".join(f"{n} {lo:.2f}~{hi:.2f}" for n, lo, hi in zip(("vx", "vy", "wz"), sp["min"], sp["max"]))
                     + "（三軸各自：小於最小值的一半 → 0，其他夾在範圍內）")
        for _ in range(3):                         # 先跑幾次推論暖機（第一次推論可能比較慢），再歸零
            self.policy.step(self.default_leg, np.zeros(12), np.zeros(3), gravity_b=np.array([0.0, 0.0, -1.0]))
        self.policy.reset()
        self.state = IDLE
        self.reason = ""
        self.enable_req = False
        self.go_req = False
        self.cmd_raw = (0.0, 0.0, 0.0)                 # (vx, wz, vy)
        self.t_cmd = -math.inf
        self.goal = None
        self.t_state = 0.0
        self.ramp_from = None
        self.ref_ok = False
        self.t_last_ref_try = -math.inf
        self.ref_msg = ""
        self.t_ref_log = -math.inf
        self.stand_gap = False
        self.last = {}            # 給 log / status 用

    # ------------------------------------------------------------------ 外部要求（ROS 回呼）
    def request_enable(self, on: bool):
        self.enable_req = bool(on)
        if not on:
            self.go_req = False

    def request_go(self, on: bool):
        self.go_req = bool(on)

    def set_cmd(self, vx: float, wz: float, t: float, vy: float = 0.0):
        self.cmd_raw = (float(vx), float(wz), float(vy))
        self.t_cmd = t

    # ------------------------------------------------------------------ 指令上限（12/14）
    def train_cmd_spec(self):
        """這個模型訓練時的指令範圍（core.CMD_SPEC 的一組），v6.3 以前的模型沒有 → None。"""
        return core.CMD_SPEC.get(self.policy.cmd_range)

    def cmd_limits(self) -> tuple:
        """目前生效的上限 (vx, vy, wz)：cmd_limit 設 0 的軸 = 訓練範圍的最大值。v6.3 以前的模型 → None。"""
        sp = self.train_cmd_spec()
        if sp is None:
            return None
        return tuple(float(lim) if lim > 0 else float(hi) for lim, hi in zip(self.p["cmd_limit"], sp["max"]))

    def set_cmd_limit(self, lim) -> tuple:
        """設定上限 (vx, vy, wz)：每軸 ≤ 0 = 用訓練最大值，其他夾在 0.01 ~ CMD_HARD_LIMIT。回傳存起來的值。"""
        out = []
        for k, v in enumerate(lim):
            v = float(v)
            out.append(0.0 if not math.isfinite(v) or v <= 0 else round(min(max(v, 0.01), CMD_HARD_LIMIT[k]), 3))
        self.p["cmd_limit"] = tuple(out)
        return self.p["cmd_limit"]

    def clamp_cmd(self, vx: float, wz: float, vy: float = 0.0):
        """把任意速度指令整理成訓練範圍，回傳 (vx, wz, vy)。
        v6.4 以後（core.CMD_SPEC[policy.cmd_range]）：三軸各自整理：|v| < 最小值的一半 → 0，其他夾在 [最小值, 上限]
          （保留正負號），可以任意組合；v6.6 以後最小 0.01，所以 0.005 以上的指令都會照送
          上限 = cmd_limits()：預設是訓練的最大值；12/14 起可以用 cmd_limit 調大（超出訓練範圍，實機測試用）
        v6.3 以前：站立 / 原地轉 / 走路（只往前、vy = 0；allow_walk_turn = False 時走路 wz = 0）"""
        p = self.p
        if not (math.isfinite(vx) and math.isfinite(wz) and math.isfinite(vy)):
            return 0.0, 0.0, 0.0
        sp = self.train_cmd_spec()
        if sp is not None:
            lims = self.cmd_limits()
            out = []
            for k, v in enumerate((vx, vy, wz)):
                lo, hi = sp["min"][k], lims[k]
                out.append(0.0 if abs(v) < 0.5 * lo else math.copysign(min(max(abs(v), lo), hi), v))
            return out[0], out[2], out[1]
        if vx < 0.05:                                    # 太小或往後（訓練沒有後退）→ 不走
            vx = 0.0
        else:
            vx = min(max(vx, p["walk_vx_min"]), p["walk_vx_max"])
        if vx > 0.0:
            wz = float(np.clip(wz, -0.5, 0.5)) if p["allow_walk_turn"] else 0.0
        elif abs(wz) < 0.05:
            wz = 0.0
        else:
            wz = math.copysign(min(max(abs(wz), p["turn_wz_min"]), p["turn_wz_max"]), wz)
        return vx, wz, 0.0

    # ------------------------------------------------------------------ 狀態切換
    def _to(self, state: str, t: float, reason: str = ""):
        if state != self.state:
            self.log(f"[狀態] {self.state} → {state}" + (f"（{reason}）" if reason else ""))
        self.state, self.t_state, self.reason = state, t, reason

    def _fault(self, t: float, q, reason: str):
        self.goal = np.array(q if q is not None else self.goal, dtype=np.float64)
        self._to(FAULT, t, reason)

    def _start_ramp(self, t: float, q, duration: float):
        self.ramp_from = np.array(q, dtype=np.float64)
        self.ramp_s = duration
        self._to(RAMP, t)

    # ------------------------------------------------------------------ 每 20 ms
    def tick(self, t: float, q, dq, joint_age: float, imu: ImuProcessor) -> dict:
        """q / dq：12 個關節角 [rad] / 角速度 [rad/s]（core.LEG_JOINTS 順序）；joint_age：距離上次讀到馬達幾秒。
        回傳 dict(actions=[...], goal=12 個目標角度或 None)。actions 可能有 'torque_on'、'torque_off'。"""
        p = self.p
        actions = []
        sample = imu.latest()
        imu_age = imu.age(t)
        grav = imu.gravity(sample)
        gyro = imu.gyro(sample)
        tilt = tilt_deg(grav) if grav is not None else float("nan")
        obs = action = None

        # 速度指令（逾時歸 0）
        vx, wz, vy = self.cmd_raw if t - self.t_cmd <= p["cmd_timeout_s"] else (0.0, 0.0, 0.0)
        vx, wz, vy = self.clamp_cmd(vx, wz, vy)

        # ---- enable 取消：任何狀態都直接關扭力 ----
        if not self.enable_req and self.state != IDLE:
            actions.append("torque_off")
            self.goal = None
            self.ref_ok = False
            self._to(IDLE, t, "enable = False")

        if self.state == IDLE:
            if self.enable_req and q is not None and joint_age <= p["joint_timeout_s"]:
                actions.append("torque_on")                # rl_driver_node 收到 /rl/torque True 會先把目標設成目前角度
                self.goal = np.array(q, dtype=np.float64)
                self._start_ramp(t, q, p["ramp_s"])

        elif self.state == STAND and (q is None or joint_age > p["joint_timeout_s"]):
            self.goal = self.default_leg.copy()          # 維持站姿
            if not self.stand_gap:
                self.stand_gap = True
                self.log(f"⚠️ STAND 時關節資料中斷 {joint_age * 1000:.0f} ms（維持站姿，不進 FAULT；恢復前不能進 POLICY）")

        elif self.state != FAULT and (q is None or joint_age > (p["joint_timeout_ramp_s"] if self.state == RAMP
                                                                else p["joint_timeout_s"])):
            self._fault(t, None, f"{self.state} 時讀不到馬達 {joint_age * 1000:.0f} ms")

        elif self.state == RAMP:
            a = smoothstep((t - self.t_state) / self.ramp_s)
            self.goal = (1 - a) * self.ramp_from + a * self.default_leg
            if a >= 1.0:
                self.ref_ok = False
                self._to(STAND, t)

        elif self.state == STAND:
            self.goal = self.default_leg.copy()
            if self.stand_gap:
                self.stand_gap = False
                self.log("關節資料恢復")
            if self.ref_ok and grav is not None and tilt > p["max_tilt_deg"]:
                self._fault(t, q, f"站姿傾斜 {tilt:.0f}°")
            elif not self.ref_ok and t - self.t_state >= p["settle_s"] and t - self.t_last_ref_try >= 0.5:
                self.t_last_ref_try = t
                override = p["sim_stand_gravity"] if p["gravity_ref"] == "sim" else None
                ok, msg = imu.capture_reference(max_acc_std=p["ref_acc_std_max"], g_override_body=override)
                if ok or msg.split("（")[0] != self.ref_msg.split("（")[0] or t - self.t_ref_log >= 3.0:
                    self.log(("✅ " if ok else "⏳ ") + msg)
                    self.t_ref_log = t
                self.ref_ok, self.ref_msg = ok, msg
            elif self.go_req and self.ref_ok and imu_age <= p["imu_timeout_s"]:
                self.policy.reset()
                self.policy.set_command(vx, vy, wz)
                self._to(POLICY, t)

        if self.state in (POLICY, STOPPING) and self.state != FAULT:
            if imu_age > p["imu_timeout_s"]:
                self._fault(t, q, f"IMU 沒有新資料 {imu_age * 1000:.0f} ms")
            elif grav is None or gyro is None:
                self._fault(t, q, "沒有重力參考 / IMU 資料")
            elif tilt > p["max_tilt_deg"]:
                self._fault(t, q, f"傾斜 {tilt:.0f}°")
            else:
                if self.state == POLICY and not self.go_req:
                    self._to(STOPPING, t, "go = False")
                if self.state == STOPPING:
                    vx, wz, vy = 0.0, 0.0, 0.0
                self.policy.set_command(vx, vy, wz)
                target = self.policy.step(q, dq, gyro, gravity_b=grav)
                obs, action = self.policy.last_obs, self.policy.last_action
                if not np.all(np.isfinite(target)):
                    self._fault(t, q, "策略輸出 NaN")
                else:
                    a = smoothstep((t - self.t_state) / p["policy_blend_s"]) if self.state == POLICY else 1.0
                    target = self.default_leg + a * (target - self.default_leg)
                    prev = self.goal if self.goal is not None else np.asarray(q)
                    step = np.clip(target - prev, -p["max_step_policy"], p["max_step_policy"])
                    self.goal = prev + step
                    if self.state == STOPPING and (self.policy.mode == core.STAND and self.policy._pending is None
                                                   or t - self.t_state > p["stop_timeout_s"]):
                        self._start_ramp(t, q, p["ramp_back_s"])

        goal = None if self.goal is None else self.jm.clamp(self.goal)
        if goal is not None:
            self.goal = goal
        rp = roll_pitch_deg(grav) if grav is not None else (float("nan"), float("nan"))
        self.last = dict(t=t, state=self.state, reason=self.reason, mode=core.MODE_NAME.get(self.policy.mode, "")
                         if self.state in (POLICY, STOPPING) else "", phase=self.policy.phase,
                         vx=vx, vy=vy, wz=wz, tilt=tilt, roll=rp[0], pitch=rp[1], imu_age=imu_age, joint_age=joint_age,
                         grav=grav, gyro=gyro, q=q, dq=dq, obs=obs, action=action, goal=goal, ref_ok=self.ref_ok,
                         lift_cm=self.policy.lift_height * 100 if self.policy.has_lift else None)
        return dict(actions=actions, goal=goal)

    def status_text(self) -> str:
        L = self.last
        if not L:
            return self.state
        s = f"{L['state']}"
        if L["reason"] and L["state"] == FAULT:
            s += f"（{L['reason']}）"
        if L["state"] in (POLICY, STOPPING):
            s += f" | 模式 {L['mode']} 指令 vx {L['vx']:+.2f} vy {L.get('vy', 0.0):+.2f} wz {L['wz']:+.2f}"
            if self.policy.has_lift:
                s += f" 抬腳 {self.policy.lift_height * 100:.1f} cm"
        s += (f" | 傾斜 {L['tilt']:.1f}°（roll {L['roll']:+.1f} pitch {L['pitch']:+.1f}）"
              f" | IMU {L['imu_age'] * 1000:.0f} ms | 重力參考 {'OK' if L['ref_ok'] else '—'}")
        return s

    def set_lift_height_cm(self, cm: float) -> float:
        """執行中改抬腳高度 [cm]（只有 v6.3 模型有效）。回傳實際用的值 [cm]。"""
        return self.policy.set_lift_height(cm / 100.0) * 100.0
