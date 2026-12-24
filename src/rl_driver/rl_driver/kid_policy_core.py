"""小人型 RL 策略的部署核心：狀態 → 47 / 48 維觀測 → onnx 推論 → 12 顆腿部馬達的目標角度。

12/10：依 onnx 自動判斷是哪一版的站姿（不用手動切換）；12/11 改成「站姿表 STANCES」：
  v6.2 以前（47 維）：舊站姿（上身正直），沒有抬腳高度
  v6.3（48 維）    ：實機 .58 stand.ini（上身前傾約 8.7°、髖 roll 外開 4°、兩腳寬 12 cm），觀測最後一格 = 抬腳高度
  v6.4（48 維）    ：同 v6.3，但髖 roll 外開 0.5°、兩腳寬 9.3 cm
  判斷順序：KidPolicy(stance=...) 有指定就用 → onnx 的標記 kid_stance（tools/export_onnx.py 匯出時寫進去）
           → 都沒有就看維度（47 = v6.2、48 = v6.3）
  v6.3 / v6.4 都是 48 維，光看維度分不出來 → v6.4 以後的模型一定要有標記，或在 yaml / 指令列指定 stance
  → 站姿請用 pol.default_leg / pol.default_pos（每個模型自己的），不要用模組層級的 DEFAULT_LEG（= 舊站姿，留著相容）

MuJoCo sim2sim（sim2sim_mujoco.py）和實機的 rl_driver 共用這一份，保證兩邊的轉換規則一樣。
只用 numpy 和 onnxruntime，不碰任何模擬器或硬體。

所有規則都跟 Isaac Lab 訓練設定一致（flat_env_cfg.py / gait.py / commands.py / rsl_rl_ppo_cfg.py）：
  觀測（47 維，順序不能改）：
    [0:3]   base 角速度（身體座標，IMU 陀螺儀）            mdp.base_ang_vel
    [3:6]   投影重力（重力方向在身體座標，靜止直立 = [0,0,-1]） mdp.projected_gravity
    [6:9]   速度指令 vx, vy, wz                              generated_commands
    [9:21]  12 個腿部關節角度 − 站姿                          joint_pos_rel（v6.1 起訓練時含零點偏移，部署時就是讀到的角度）
    [21:33] 12 個腿部關節速度                                joint_vel_rel
    [33:45] 上一步策略輸出（已 clip 到 ±4）                    last_action
    [45:47] 步態時鐘 [sin 2πφ, cos 2πφ]，站立模式給 [0, 0]      gait_phase_obs
    [47]    （v6.3 以後）抬腳高度指令 (h − 0.035) / 0.015，h = 2~5 cm  lift_height_obs
  時鐘相位 φ = (k × 0.02 / 0.72 + 0.99) mod 1，k = 從啟動策略起算的控制步數
  動作：目標角度 = 站姿 + 0.25 × clip(輸出, −4, 4)
  指令模式：站立（全 0）/ 走路（其他，vx、vy、wz 可以單獨或同時；範圍見 CMD_SPEC）；站立 ↔ 走路 的切換要等節拍器的雙腳支撐區間
           （相位在 [0.45, 0.5) 或 [0.95, 1)），跟訓練時 commands.py 一樣。
關節順序 = 馬達 ID 10~21：
  L: hip_joint(yaw) ass(roll) thight(pitch) calves(膝) ankle(踝 pitch) soles_of_feet(踝 roll)，接著 R 同樣順序。
"""

from __future__ import annotations

import math
import re

import numpy as np

LEG_JOINTS = [
    "Lhip_jointJoint", "LassJoint", "LthightJoint", "LcalvesJoint", "LankleJoint", "Lsoles_of_feetJoint",
    "Rhip_jointJoint", "RassJoint", "RthightJoint", "RcalvesJoint", "RankleJoint", "Rsoles_of_feetJoint",
]
# 模擬站姿（沒列的 = 0）
# v6.2 以前：kid_humanoid.py 的 init_state（上身正直）
DEFAULT_POS_V62 = {"LthightJoint": -0.67, "RthightJoint": -0.67, "LcalvesJoint": 1.10, "RcalvesJoint": 1.10,
                   "LankleJoint": -0.43, "RankleJoint": -0.43}
# v6.3：flat_env_cfg.py 的 KID_STAND_POS（實機 .58 stand.ini 左右對稱化、腳底平貼；腳底平貼時上身前傾約 8.7°）
DEFAULT_POS_V63 = {
    "Lhip_jointJoint": 0.0107, "LassJoint": -0.0698, "LthightJoint": -0.6404,
    "LcalvesJoint": 0.9656, "LankleJoint": -0.4778, "Lsoles_of_feetJoint": 0.0674,
    "Rhip_jointJoint": -0.0107, "RassJoint": 0.0698, "RthightJoint": -0.6404,
    "RcalvesJoint": 0.9656, "RankleJoint": -0.4778, "Rsoles_of_feetJoint": -0.0674,
}
# v6.4：髖 yaw 跟 stand.ini 一樣 ±0.0107、髖 roll 外開 0.5°、腳踝 roll ±0.0088（腳底平貼）；前後方向跟 v6.3 一樣 → 上身前傾一樣 8.7°
DEFAULT_POS_V64 = {
    "Lhip_jointJoint": 0.0107, "LassJoint": -0.0087, "LthightJoint": -0.6404,
    "LcalvesJoint": 0.9656, "LankleJoint": -0.4778, "Lsoles_of_feetJoint": 0.0088,
    "Rhip_jointJoint": -0.0107, "RassJoint": 0.0087, "RthightJoint": -0.6404,
    "RcalvesJoint": 0.9656, "RankleJoint": -0.4778, "Rsoles_of_feetJoint": -0.0088,
}
# 每一版的站姿資料：
#   pos      站姿關節角（= 訓練的 init_state / 動作的中心）
#   dim      觀測維度
#   base_z   站姿時骨盆高度 [m]（模擬初始高度）
#   gravity  站姿時的重力方向（身體座標；controller gravity_ref = "sim" 時用）
#   pitch    站姿腳底平貼時上身前傾 [rad]（= 訓練出生姿態；模擬出生姿態用）
STANCES = {
    "v6.2": dict(pos=DEFAULT_POS_V62, dim=47, base_z=0.292, gravity=(-0.0027, 0.0004, -1.0), pitch=0.0,
                 desc="v6.2 以前（舊站姿、上身正直）"),
    "v6.3": dict(pos=DEFAULT_POS_V63, dim=48, base_z=0.2974, gravity=(0.1513, 0.0, -0.9885), pitch=math.radians(8.7),
                 desc="v6.3（stand.ini 站姿、兩腳寬 12 cm + 抬腳高度）"),
    "v6.4": dict(pos=DEFAULT_POS_V64, dim=48, base_z=0.2979, gravity=(0.1513, 0.0, -0.9885), pitch=math.radians(8.7),
                 desc="v6.4（髖 roll 0.5°、兩腳寬 9.3 cm + 抬腳高度）"),
}
STANCE_BY_DIM = {47: "v6.2", 48: "v6.3"}           # onnx 沒有標記時，依維度猜（v6.4 以後要有標記或手動指定）
ONNX_STANCE_KEY = "kid_stance"                     # onnx metadata 裡的標記名稱
# 相容（12/10 的寫法，依維度）：48 維 = v6.3
STAND_BASE_Z = {47: STANCES["v6.2"]["base_z"], 48: STANCES["v6.3"]["base_z"]}
STAND_GRAVITY = {47: STANCES["v6.2"]["gravity"], 48: STANCES["v6.3"]["gravity"]}
STAND_PITCH = {47: STANCES["v6.2"]["pitch"], 48: STANCES["v6.3"]["pitch"]}
DEFAULT_POS_BY_DIM = {47: DEFAULT_POS_V62, 48: DEFAULT_POS_V63}
# 抬腳高度指令（v6.3）：觀測 = (h − CENTER) / SCALE
LIFT_RANGE = (0.02, 0.05)
LIFT_OBS_CENTER = 0.035
LIFT_OBS_SCALE = 0.015


def leg_array(pos: dict) -> np.ndarray:
    return np.array([pos.get(j, 0.0) for j in LEG_JOINTS], dtype=np.float32)


# 相容：舊程式直接用的模組層級站姿（= v6.2 舊站姿）。新程式請用 KidPolicy.default_leg
DEFAULT_POS = DEFAULT_POS_V62
DEFAULT_LEG = leg_array(DEFAULT_POS)

STEP_DT = 0.02          # 控制週期 50 Hz
GAIT_PERIOD = 0.72      # 完整週期 = 2 × 單步 0.36 s
SWING_RATIO = 0.45      # (1 − T_DSP 0.1) / 2
PHASE_OFFSET = 0.99
ACTION_SCALE = 0.25
CLIP_ACTIONS = 4.0

# 模式：12/12 起只分「站立」和「走路」（原地轉、平移、前後走、組合都算走路）；
# 策略的觀測裡沒有模式，模式只決定步態時鐘開關（站立 = 關）和進出站立要等雙腳支撐。INPLACE 留著相容，不再使用
STAND, INPLACE, WALK = 0, 1, 2
MODE_NAME = {STAND: "站立", INPLACE: "走路", WALK: "走路"}

# 每一版訓練的速度指令範圍（部署端整理指令、sim2sim 提示「超出訓練範圍」用）
#   三軸各自 0 或 min ≤ |v| ≤ max（commands.py independent_axes）；順序 (vx, vy, wz)
#   v6.4 / v6.5：vx 0.10~0.25（前後）、vy 0.10~0.25、wz 0.10~0.30
#   v6.6 以後（12/14 加）：vx 0.01~0.30、vy 0.01~0.10、wz 0.01~0.30
#   v6.3 以前：原地轉 |wz| 0.15~0.3、走路 vx 0.1~0.25 / |vy| ≤ 0.1 / wz 朝向控制（約 ±0.5），沒有後退（不在這張表，controller 另外處理）
CMD_SPEC = {
    "v6.4": dict(min=(0.10, 0.10, 0.10), max=(0.25, 0.25, 0.30)),
    "v6.10": dict(min=(0.01, 0.01, 0.01), max=(0.30, 0.10, 0.30)),
}
ONNX_SOURCE_KEY = "source_checkpoint"              # onnx metadata：匯出時的訓練 checkpoint 路徑（tools/export_onnx.py 寫進去）


def cmd_range_from_source(source: str, stance: str) -> str | None:
    """從訓練 checkpoint 的路徑（…/2026-12-13_14-00-55_v6_10_ft/model_35485.pt）看出指令範圍。
    v6.5 ~ v6.10 的站姿跟 v6.4 一樣（onnx 站姿標記都是 v6.4），但 v6.6 起指令範圍不同，只能從訓練資料夾名稱分。
    看不出來 → None。"""
    m = re.search(r"_v(\d+)_(\d+)_", source or "")
    if stance != "v6.4" or not m:
        return None
    return "v6.10" if (int(m.group(1)), int(m.group(2))) >= (6, 6) else "v6.4"


def projected_gravity_from_quat(q_wxyz) -> np.ndarray:
    """IMU 姿態四元數（w, x, y, z，身體 → 世界）→ 重力方向在身體座標 = R^T · [0, 0, −1]。"""
    w, x, y, z = q_wxyz
    # R 的第三列（世界 z 軸在身體座標的分量）取負號
    return -np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], dtype=np.float32)


def yaw_from_quat(q_wxyz) -> float:
    """姿態四元數（w, x, y, z，身體 → 世界）→ 朝向 yaw [rad]，逆時針為正（往左轉 yaw 變大）。"""
    w, x, y, z = q_wxyz
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap_to_pi(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def classify(vx: float, vy: float, wz: float, eps: float = 1e-3) -> int:
    """全 0 = 站立，其他都是走路（12/12 起不再分原地轉）。"""
    return STAND if abs(vx) < eps and abs(vy) < eps and abs(wz) < eps else WALK


class KidPolicy:
    """用法（每 20 ms 呼叫一次 step）：

        pol = KidPolicy("policy.onnx")
        pol.reset()
        pol.set_command(0.2, 0.0, 0.0)               # 隨時可以改；進出站立會等雙腳支撐
        target = pol.step(joint_pos, joint_vel, gyro, quat_wxyz=q)   # 12 個目標角度 [rad]
    """

    def __init__(self, onnx_path: str, lift_height: float = 0.03, stance: str | None = None,
                 cmd_range: str | None = None):
        """stance：None 或 "auto" = 自動（onnx 標記 → 維度）；或直接指定 "v6.2" / "v6.3" / "v6.4"。
        cmd_range（12/14）：速度指令範圍 None 或 "auto" = 自動（onnx 的訓練資料夾名稱 → 站姿版本）；或直接指定 CMD_SPEC 的代號。"""
        import onnxruntime as ort  # noqa: PLC0415

        self.session = ort.InferenceSession(onnx_path, providers=["CPUExecutionProvider"])
        inp = self.session.get_inputs()[0]
        self.input_name = inp.name
        dim = inp.shape[-1]
        if dim not in STANCE_BY_DIM:
            raise ValueError(f"策略的觀測維度是 {dim}，只支援 47（v6.2 以前）或 48（v6.3 以後）")
        self.obs_dim = int(dim)
        tag = self.session.get_modelmeta().custom_metadata_map.get(ONNX_STANCE_KEY)
        if stance and stance != "auto":
            name, how = stance, "手動指定"
        elif tag:
            name, how = tag, "onnx 標記"
        else:
            name, how = STANCE_BY_DIM[self.obs_dim], f"依維度 {self.obs_dim}（onnx 沒有 {ONNX_STANCE_KEY} 標記）"
        if name not in STANCES:
            raise ValueError(f"不認得的站姿版本「{name}」（{how}），可以用的：{', '.join(STANCES)}")
        st = STANCES[name]
        if st["dim"] != self.obs_dim:
            raise ValueError(f"站姿 {name}（{how}）要 {st['dim']} 維的模型，這個 onnx 是 {self.obs_dim} 維")
        if tag and stance and stance != "auto" and tag != stance:
            print(f"⚠ onnx 標記是 {tag}，但手動指定 {stance} → 用 {stance}")
        self.stance = name
        self.stance_source = how
        # 速度指令範圍（12/14）：v6.6 以後跟 v6.4 站姿一樣但範圍不同
        src = self.session.get_modelmeta().custom_metadata_map.get(ONNX_SOURCE_KEY, "")
        if cmd_range and cmd_range != "auto":
            if cmd_range not in CMD_SPEC:
                raise ValueError(f"不認得的指令範圍「{cmd_range}」，可以用的：{', '.join(CMD_SPEC)}")
            self.cmd_range, self.cmd_range_source = cmd_range, "手動指定"
        else:
            r = cmd_range_from_source(src, name)
            self.cmd_range, self.cmd_range_source = (r, "訓練資料夾名稱") if r else (name, "跟站姿版本")
        self.version = st["desc"]
        self.default_pos = st["pos"]
        self.default_leg = leg_array(self.default_pos)
        self.stand_base_z = st["base_z"]
        self.stand_gravity = st["gravity"]
        self.stand_pitch = st["pitch"]
        self.has_lift = self.obs_dim == 48
        self.lift_height = 0.03
        self.set_lift_height(lift_height)
        self.reset()

    def set_lift_height(self, h: float) -> float:
        """抬腳高度指令 [m]（只有 v6.3 有效），夾在訓練範圍 2~5 cm。回傳實際用的值。"""
        self.lift_height = float(min(max(h, LIFT_RANGE[0]), LIFT_RANGE[1]))
        return self.lift_height

    # ------------------------------------------------------------------ 狀態
    def reset(self):
        self.k = 0                                       # 控制步數（時鐘用）
        self.last_action = np.zeros(12, dtype=np.float32)
        self.mode = STAND
        self.cmd = np.zeros(3, dtype=np.float32)
        self._pending = None                             # (mode, cmd) 等雙腳支撐才套用
        self.last_obs = None

    @property
    def phase(self) -> float:
        return (self.k * STEP_DT / GAIT_PERIOD + PHASE_OFFSET) % 1.0

    def in_double_support(self) -> bool:
        p = self.phase
        return (SWING_RATIO <= p < 0.5) or (p >= 0.5 + SWING_RATIO)

    # ------------------------------------------------------------------ 指令
    def set_command(self, vx: float, vy: float, wz: float):
        """設定速度指令。模式依指令自動判斷：全 0 = 站立、其他 = 走路。"""
        new_mode = classify(vx, vy, wz)
        cmd = np.array([vx, vy, wz], dtype=np.float32) if new_mode != STAND else np.zeros(3, dtype=np.float32)
        if (new_mode == STAND) != (self.mode == STAND) and not self.in_double_support():
            self._pending = (new_mode, cmd)              # 進出站立：等雙腳支撐
        else:
            self.mode, self.cmd, self._pending = new_mode, cmd, None

    # ------------------------------------------------------------------ 每 20 ms
    def build_obs(self, joint_pos, joint_vel, gyro, gravity_b) -> np.ndarray:
        clock = np.zeros(2, dtype=np.float32)
        if self.mode != STAND:
            ph = 2 * math.pi * self.phase
            clock[:] = (math.sin(ph), math.cos(ph))
        parts = [
            np.asarray(gyro, dtype=np.float32),
            np.asarray(gravity_b, dtype=np.float32),
            self.cmd,
            np.asarray(joint_pos, dtype=np.float32) - self.default_leg,
            np.asarray(joint_vel, dtype=np.float32),
            self.last_action,
            clock,
        ]
        if self.has_lift:
            parts.append(np.array([(self.lift_height - LIFT_OBS_CENTER) / LIFT_OBS_SCALE], dtype=np.float32))
        return np.concatenate(parts).astype(np.float32)

    def step(self, joint_pos, joint_vel, gyro, quat_wxyz=None, gravity_b=None) -> np.ndarray:
        """joint_pos / joint_vel：12 個，LEG_JOINTS 順序；gyro：身體座標角速度；
        姿態給 quat_wxyz（身體 → 世界）或直接給 gravity_b。回傳 12 個目標角度 [rad]。"""
        if gravity_b is None:
            gravity_b = projected_gravity_from_quat(quat_wxyz)
        if self.k > 0 and self._pending is not None and self.in_double_support():
            self.mode, self.cmd = self._pending
            self._pending = None
        obs = self.build_obs(joint_pos, joint_vel, gyro, gravity_b)
        self.last_obs = obs
        action = self.session.run(None, {self.input_name: obs[None, :]})[0][0]
        action = np.clip(action, -CLIP_ACTIONS, CLIP_ACTIONS).astype(np.float32)
        self.last_action = action
        self.k += 1
        return self.default_leg + ACTION_SCALE * action
