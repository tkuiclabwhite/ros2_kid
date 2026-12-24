#!/usr/bin/env python3
"""全身 Dynamixel driver（ID 1–23）：原本 motor_control/driver_node 的全部介面 + RL 腿部模式。

做法 A（12/10）：這一支直接取代 motor_control 的 driver_node（兩支不能同時跑，序列埠只能給一支用）。
  啟動：ros2 launch rl_driver rl_policy.launch.py（= camera.launch.py 的完整系統，driver 換成這支 + rl_policy）
  - 網頁、motionpackage、walking、頭部控制用的 topic 和原本 driver 完全一樣（刻度、ID 字串、同樣的 topic 名稱）
  - 另外多一組 /rl/* 介面給 rl_policy：腿（ID 10–21）用弧度控制，和 Isaac Lab 同一套關節名稱 / 零點 / 正方向

腿的「擁有者」只有一個（仲裁）：
  lab 模式（開機預設）  腿和全身一樣聽 /joint_commands（刻度 + Profile Velocity），行為同原本 driver
  RL 模式               收到 /rl/torque True 進入：腿只聽 /rl/joint_command（弧度），/joint_commands 裡腿的部分會被忽略；
                        手、腰（ID 9）、頭照樣聽 /joint_commands、Head_Topic
  離開 RL 模式（腿交回 lab，目標 = 目前位置，不會跳）：
    1. /rl/torque False           → 腿關扭力（和以前一樣，⚠️ 腿會軟掉）
    2. /set_torque 碰到腿（ID 0 = 全部，或 ID 10–21）→ 照 /set_torque 的內容開 / 關扭力（網頁按扭力 = 人接手）
  模式變化發布在 /rl/active（latched）；rl_policy 看到 True → False 會自己回 IDLE。

和原本 motor_control/driver_node 不一樣的地方（介面相同，內部做法不同）：
  1. 每個 U2D2「先讀再寫」（原本先寫再讀）→ 讀的時候上一次的寫入早已傳完，一圈約 5 ms
  2. 一定會讀速度（RL 要用）：讀取視窗 128/8 B，read_current 開時 126/10 B；/set_motor_read 只切換電流
  3. RL 模式時腿的 Profile Velocity / Acceleration 寫 0（不限速，接近模擬的 PD），位置環增益寫 rl_p/i/d_gain；
     離開 RL 模式時增益寫回開機時讀到的值。增益用 GroupSyncWrite 一個封包寫完（不會讓迴圈停住）
  4. RL 模式的腿有安全處理：關節範圍夾限、每圈最大變化量 max_step_rad、指令逾時（cmd_timeout_s）就停在原地
  5. write_on_command：收到 /rl/joint_command 馬上寫腿（只寫腿），不用等下一圈
  6. hip_pitch_forward_deg：只影響 RL 模式的弧度換算（ID 12、18 零點平移），lab 模式的刻度不受影響

Topics（和原本 driver 相同的部分）
  訂閱 /joint_commands   sensor_msgs/JointState      name = str(ID), position = 目標刻度, velocity = Profile Velocity
  訂閱 /set_torque       std_msgs/Int16MultiArray    [ID(0 = 全部), state]；state 1 時目標先設成目前位置
  訂閱 Head_Topic        tku_msgs/HeadPackage        id 1 → 馬達 22、id 2 → 馬達 23；position 刻度、speed
  訂閱 /set_motor_read   std_msgs/Int16MultiArray    [field(0 = 速度, 1 = 電流), state]
  訂閱 /latency_ping     std_msgs/String             網頁延遲監測 → /latency_pong
  發布 /joint_states     sensor_msgs/JointState      name = str(ID), position = 目前刻度（讀不到 = 0.0）
  發布 /joint_velocities sensor_msgs/JointState      velocity = 原始單位（0.229 rpm）
  發布 /joint_currents   sensor_msgs/JointState      effort = 原始單位（≈ 2.69 mA）
  發布 /torque_state     std_msgs/Int16MultiArray    latched，index 0 = ID 1；每秒重發
  發布 /latency_pong、/motor_timing  std_msgs/String  JSON（網頁 WalkingInterface 的延遲表）
  參數 read_velocity / read_current 可在執行中改（ros2 param set）
Topics（RL）
  訂閱 /rl/joint_command sensor_msgs/JointState      name = URDF 關節名稱, position = 目標角度 [rad]（只在 RL 模式有效）
  訂閱 /rl/torque        std_msgs/Bool               True = 進 RL 模式 + 腿開扭力；False = 腿關扭力 + 離開 RL 模式
  發布 /rl/joint_states  sensor_msgs/JointState      腿 12 顆 position [rad]、velocity [rad/s]，每圈一次（不分模式）
  發布 /rl/active        std_msgs/Bool               latched，True = RL 模式（只在變化時發）
"""

import json
import math
import os
import threading
import time
from collections import defaultdict

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int16MultiArray, String
from tku_msgs.msg import HeadPackage

from dynamixel_sdk import COMM_SUCCESS, GroupSyncRead, GroupSyncWrite, PacketHandler, PortHandler

# ==== Dynamixel X 系列控制表 ====
ADDR_TORQUE_ENABLE = 64
ADDR_POS_D_GAIN = 80             # 2 bytes；D(80) I(82) P(84) 連在一起 → 一次同步寫 6 bytes
ADDR_POS_I_GAIN = 82
ADDR_POS_P_GAIN = 84
ADDR_PROFILE_ACCELERATION = 108  # 加速度(4) + 速度(4) + 目標位置(4) 連在一起 → 一次同步寫 12 bytes
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_CURRENT = 126
ADDR_PRESENT_VELOCITY = 128
ADDR_PRESENT_POSITION = 132
LEN_SYNC_WRITE_ALL = 12
PROTOCOL_VERSION = 2.0
ERR_MASK_NO_ALERT = 0x7F         # error byte bit7 = Alert（指令照樣執行），只看 bit0~6
ALL_TARGET_IDS = list(range(1, 24))
RESCAN_S = 2.0                   # 掃不到馬達的 U2D2：每隔幾秒在背景重掃一次
TICKS_PER_RAD = 4096.0 / (2.0 * math.pi)
VEL_UNIT_RAD_S = 0.229 * 2.0 * math.pi / 60.0   # 速度 1 單位 = 0.229 rpm

# ==== 腿部關節設定（7-5 實測）====
# ID: (URDF 關節名稱, 打直時的刻度, 方向, 下限 rad, 上限 rad)   上下限取自 URDF
# 12/10：「打直時的刻度」改由 yaml 的 leg_zero_ticks 設定（每台機器人各自的 yaml）；
#        下表的刻度只是 yaml 沒寫 leg_zero_ticks 時的預設值（= 第一台 192.168.1.59 的實測）
LEG_JOINTS = {
    10: ("Lhip_jointJoint",     2053, +1, -0.838, 0.421),
    11: ("LassJoint",           2046, +1, -0.314, 0.314),
    12: ("LthightJoint",        2081, +1, -2.050, 0.648),
    13: ("LcalvesJoint",        2023, +1, -1.639, 2.317),
    14: ("LankleJoint",         2057, -1, -1.645, 1.820),
    15: ("Lsoles_of_feetJoint", 2031, -1, -1.081, 1.081),
    16: ("Rhip_jointJoint",     2036, +1, -0.421, 0.851),
    17: ("RassJoint",           2056, +1, -0.314, 0.314),
    18: ("RthightJoint",        2020, -1, -2.053, 0.645),
    19: ("RcalvesJoint",        2075, -1, -1.639, 2.317),
    20: ("RankleJoint",         2042, +1, -1.645, 1.820),
    21: ("Rsoles_of_feetJoint", 2065, -1, -1.081, 1.081),
}
LEG_IDS = sorted(LEG_JOINTS)
NAME_TO_ID = {v[0]: k for k, v in LEG_JOINTS.items()}

# 零點平移 [rad]（實機角度 = 策略的角度 + TRIM_RAD）。由 hip_pitch_forward_deg 參數設定，只影響 RL 的弧度換算。
TRIM_RAD = {}


def tick_to_rad(mid, tick):
    _, zero, d, _, _ = LEG_JOINTS[mid]
    return d * (tick - zero) / TICKS_PER_RAD - TRIM_RAD.get(mid, 0.0)


def rad_to_tick(mid, rad):
    _, zero, d, _, _ = LEG_JOINTS[mid]
    return int(round(zero + d * (rad + TRIM_RAD.get(mid, 0.0)) * TICKS_PER_RAD))


def signed32(v):
    return v - 4294967296 if v > 0x7FFFFFFF else v


def signed16(v):
    return v - 65536 if v > 0x7FFF else v


def usb_latency_timer(port_name):
    """讀 Linux 的 USB latency_timer [ms]；讀不到回傳 (None, None)。"""
    try:
        dev = os.path.basename(os.path.realpath(port_name))        # /dev/U2D2_P1 → ttyUSB0
        with open(f"/sys/bus/usb-serial/devices/{dev}/latency_timer") as f:
            return int(f.read().strip()), dev
    except Exception:  # noqa: BLE001
        return None, None


class _Stat:
    """累積一段時間內的 ms 數值，取 avg / max 後清空（和原本 driver 相同，給網頁延遲表用）。"""

    def __init__(self):
        self.n, self.sum, self.max = 0, 0.0, 0.0

    def add(self, ms):
        self.n += 1
        self.sum += ms
        self.max = max(self.max, ms)

    def take(self):
        if self.n == 0:
            return None
        d = {"avg": self.sum / self.n, "max": self.max}
        self.n, self.sum, self.max = 0, 0.0, 0.0
        return d


class RLDriver(Node):
    def __init__(self):
        super().__init__("rl_driver")
        # ---- 原本 driver 的參數 ----
        self.declare_parameter("baudrate", 1000000)
        self.declare_parameter("ports", ["/dev/U2D2_P1", "/dev/U2D2_P2", "/dev/U2D2_P3"])
        self.declare_parameter("read_velocity", True)    # 相容用：速度一定會讀
        self.declare_parameter("read_current", False)
        # ---- RL / 迴圈參數 ----
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("max_step_rad", 0.60)     # RL 模式每次寫入目標最多變化
        self.declare_parameter("cmd_timeout_s", 0.2)     # RL 模式超過這麼久沒收到指令 → 停在原地
        self.declare_parameter("stats_period_s", 5.0)    # 每隔幾秒在終端機印一次迴圈時間（0 = 不印）
        self.declare_parameter("p_gain", 800)            # RL 模式腿的位置環增益（-1 = 不寫）
        self.declare_parameter("i_gain", 0)
        self.declare_parameter("d_gain", 0)
        self.declare_parameter("write_on_command", True)
        self.declare_parameter("fast_clear", True)
        self.declare_parameter("hip_pitch_forward_deg", 0.0)
        self.declare_parameter("leg_zero_ticks", [0])      # ID 10~21 腿打直時的刻度；[0] = 沒設定，用程式內的預設表

        self.baudrate = self.get_parameter("baudrate").value
        self.port_list = list(self.get_parameter("ports").value)
        self.read_velocity = bool(self.get_parameter("read_velocity").value)
        self.read_current = bool(self.get_parameter("read_current").value)
        self.max_step = float(self.get_parameter("max_step_rad").value)
        self.cmd_timeout = float(self.get_parameter("cmd_timeout_s").value)
        self.stats_period = float(self.get_parameter("stats_period_s").value)
        self.rl_gains = (int(self.get_parameter("p_gain").value), int(self.get_parameter("i_gain").value),
                         int(self.get_parameter("d_gain").value))
        self.write_on_command = bool(self.get_parameter("write_on_command").value)
        self.fast_clear = bool(self.get_parameter("fast_clear").value)
        zeros = [int(v) for v in self.get_parameter("leg_zero_ticks").value]
        if zeros != [0]:
            if len(zeros) != 12 or not all(1500 <= z <= 2600 for z in zeros):
                raise ValueError(f"leg_zero_ticks 要 12 個 1500~2600 的刻度（ID 10~21），實際是 {zeros}")
            for mid, z in zip(LEG_IDS, zeros):
                name, _, d, lo, hi = LEG_JOINTS[mid]
                LEG_JOINTS[mid] = (name, z, d, lo, hi)
            self.get_logger().info("腿部零點（yaml leg_zero_ticks）：" + ", ".join(f"{m}:{LEG_JOINTS[m][1]}" for m in LEG_IDS))
        else:
            self.get_logger().warn("yaml 沒有設定 leg_zero_ticks，腿部零點用程式內的預設表（第一台 .59 的實測）："
                                   + ", ".join(f"{m}:{LEG_JOINTS[m][1]}" for m in LEG_IDS))
        fwd = float(self.get_parameter("hip_pitch_forward_deg").value)
        if fwd != 0.0:
            # 大腿往前（模擬角度變負）= 前傾，所以實機角度 = 策略角度 − fwd
            TRIM_RAD.update({12: -math.radians(fwd), 18: -math.radians(fwd)})
            self.get_logger().warn(f"髖 pitch 前傾補償 {fwd:+.1f}°（只影響 RL 模式）：ID 12 零點 {LEG_JOINTS[12][1]} → "
                                   f"{rad_to_tick(12, 0.0)}、ID 18 零點 {LEG_JOINTS[18][1]} → {rad_to_tick(18, 0.0)}")

        # ---- 全身狀態（刻度，和原本 driver 相同）----
        self.joint_data = defaultdict(lambda: {"present": None, "present_vel": 0, "present_cur": 0,
                                               "goal": None, "velocity": 0, "accel": 0})
        self.stamp = defaultdict(float)                  # 每顆最後一次讀取成功的時間（monotonic）
        self.head_map = {1: 22, 2: 23}
        self.ports = {}                                  # port_name → {'ph','gw','gr','gw_gain','ids','alive'}
        self.id_port_map = {}
        self.port_expected = {}                          # port_name → 第一次掃到的 ID（重連時要找回來的）
        self._reconnecting = set()
        self.torque_enable = {mid: 0 for mid in ALL_TARGET_IDS}
        self._torque_lock = threading.Lock()
        self.lab_gains = {}                              # 開機讀到的腿部增益（離開 RL 模式時寫回）

        # ---- RL 狀態（弧度）----
        self.rl_mode = False
        self.rl_goal = {mid: None for mid in LEG_IDS}    # 實際送出的目標（經過安全處理）
        self.rl_cmd = {mid: None for mid in LEG_IDS}     # 收到的原始指令
        self.last_rl_cmd_time = 0.0
        self._written_since_read = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.torque_state_pub = self.create_publisher(Int16MultiArray, "/torque_state", latched)
        self.rl_active_pub = self.create_publisher(Bool, "/rl/active", latched)

        self.get_logger().info(f"正在初始化 U2D2 Ports... Baudrate: {self.baudrate}")
        found = self._init_hardware_blind()
        for port_name, ids in found.items():              # 開機時掃不到馬達的 U2D2（電源還沒開？）→ 背景每 2 秒重掃
            if not ids:
                self._trigger_reconnect(port_name, f"開機時掃不到任何馬達（電源有開嗎？），每 {RESCAN_S:g} 秒自動重掃")

        # ---- 原本 driver 的介面 ----
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.vel_pub = self.create_publisher(JointState, "/joint_velocities", 10)
        self.cur_pub = self.create_publisher(JointState, "/joint_currents", 10)
        self.create_subscription(JointState, "/joint_commands", self._command_cb, 10)
        self.create_subscription(Int16MultiArray, "/set_torque", self._torque_cb, 10)
        self.create_subscription(HeadPackage, "Head_Topic", self._head_cb, 10)
        self.create_subscription(Int16MultiArray, "/set_motor_read", self._read_mode_cb, 10)
        self.latency_pong_pub = self.create_publisher(String, "/latency_pong", 10)
        self.motor_timing_pub = self.create_publisher(String, "/motor_timing", 10)
        self.create_subscription(String, "/latency_ping", self._latency_ping_cb, 10)
        self.add_on_set_parameters_callback(self._param_cb)

        # ---- RL 介面 ----
        self.rl_state_pub = self.create_publisher(JointState, "/rl/joint_states", 10)
        self.create_subscription(JointState, "/rl/joint_command", self._rl_cmd_cb, 10)
        self.create_subscription(Bool, "/rl/torque", self._rl_torque_cb, 10)
        self._publish_rl_active()

        # ---- 統計 ----
        self._st_cmd_age, self._st_cmd_wait = _Stat(), _Stat()
        self._st_loop_period, self._st_loop_busy = _Stat(), _Stat()
        self._st_ports = {}                              # port_name → {'write','read','fail'}
        self._cmd_pending_t = None
        self._last_loop_t = None
        self._log = dict(loop=[], read=[], write=[], period=[], read_fail=0, cb_writes=0, ignored_leg_cmds=0)
        self._last_stats = time.monotonic()

        period = 1.0 / float(self.get_parameter("rate_hz").value)
        self.create_timer(period, self._control_loop)
        self.create_timer(1.0, self._publish_motor_timing)
        self.create_timer(1.0, self._publish_torque_state)   # rosbridge 不一定補 latched，每秒重發
        addr, length = self._get_read_params()
        self.get_logger().info(f"Driver Ready（全身 + RL）：{1.0 / period:.0f} Hz，讀取 addr={addr} len={length}B，"
                               f"current={'ON' if self.read_current else 'OFF'}｜腿目前 lab 模式（送 /rl/torque True 進 RL 模式）")

    # ================================================================== 讀取模式
    def _get_read_params(self):
        if self.read_current:
            return ADDR_PRESENT_CURRENT, 10    # 電流(2) + 速度(4) + 位置(4)
        return ADDR_PRESENT_VELOCITY, 8        # 速度(4) + 位置(4)（RL 要速度，一定讀）

    def _reinit_readers(self):
        addr, length = self._get_read_params()
        for port_name, port in list(self.ports.items()):
            if not port.get("alive"):
                continue
            try:
                gr = GroupSyncRead(port["ph"], port["pk"], addr, length)
                for mid in port["ids"]:
                    gr.addParam(mid)
                port["gr"] = gr
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f"重建 {port_name} reader 失敗: {e}")
        self.get_logger().info(f"讀取模式已切換: addr={addr} len={length}B  current={'ON' if self.read_current else 'OFF'}")

    def _param_cb(self, params):
        changed = False
        for p in params:
            if p.name == "read_velocity" and isinstance(p.value, bool):
                self.read_velocity = p.value            # 相容用，不影響讀取（速度一定讀）
            elif p.name == "read_current" and isinstance(p.value, bool):
                self.read_current = p.value
                changed = True
        if changed:
            self._reinit_readers()
        return SetParametersResult(successful=True)

    def _read_mode_cb(self, msg: Int16MultiArray):
        """[field, state]：field 0 = 速度（相容用，速度一定讀）、1 = 電流。"""
        if len(msg.data) < 2:
            return
        field, state = msg.data[0], bool(msg.data[1])
        if field == 0:
            self.read_velocity = state
        elif field == 1 and self.read_current != state:
            self.read_current = state
            self._reinit_readers()

    # ================================================================== 硬體初始化（同原本 driver）
    def _init_hardware_blind(self, target_ports=None, quiet=False):
        """掃描並綁定馬達。回傳 {port_name: 掃到的 ID set}。
        掃不到任何馬達（或打不開）的 U2D2 不會標成可用（alive = False），由 _trigger_reconnect 在背景重掃。
        quiet = True：背景重掃時不印每一顆的掃描結果（只印最後結果）。"""
        if target_ports is None:
            target_ports = self.port_list
        addr, length = self._get_read_params()
        result = {}
        for port_name in target_ports:
            result[port_name] = set()
            expected = self.port_expected.get(port_name, set())
            try:
                lat, dev = usb_latency_timer(port_name)
                if lat is not None and lat > 1 and not quiet:
                    self.get_logger().warn(f"{port_name}（{dev}）USB latency_timer = {lat} ms，建議改成 1："
                                           f"echo 1 | sudo tee /sys/bus/usb-serial/devices/{dev}/latency_timer")
                ph = PortHandler(port_name)
                if not (ph.openPort() and ph.setBaudRate(self.baudrate)):
                    if not quiet:
                        self.get_logger().warn(f"無法開啟 Port: {port_name}（裝置不存在，或原本的 dynamixel_driver 還在跑？）")
                    self.ports[port_name] = {"ph": None, "ids": set(), "alive": False}
                    continue
                # SDK 每次送封包前 clearPort() = ser.flush()（等輸出送完）；fast_clear 改成只清輸入緩衝區
                # （原本 motor_control 是改成什麼都不做；false = 維持 SDK 原本的 flush）
                if self.fast_clear:
                    ph.clearPort = (lambda p=ph: p.ser.reset_input_buffer())
                pk = PacketHandler(PROTOCOL_VERSION)
                gw = GroupSyncWrite(ph, pk, ADDR_PROFILE_ACCELERATION, LEN_SYNC_WRITE_ALL)
                gw_gain = GroupSyncWrite(ph, pk, ADDR_POS_D_GAIN, 6)
                gr = GroupSyncRead(ph, pk, addr, length)
                scan_ids = sorted(expected) or ALL_TARGET_IDS    # 重連：只找原本在這條線上的；第一次：全部掃
                found = set()
                for mid in scan_ids:
                    _, res, _ = pk.ping(ph, mid)
                    if res == COMM_SUCCESS:
                        gr.addParam(mid)
                        found.add(mid)
                        self.joint_data[mid]["goal"] = None
                        te = self._read_torque_enable(pk, ph, mid)
                        # 扭力開著：初始目標用馬達原本的 Goal Position（不是現在位置，否則負重下垂量會變成新目標）
                        if te:
                            gval, gres, gerr = pk.read4ByteTxRx(ph, mid, ADDR_GOAL_POSITION)
                            if gres == COMM_SUCCESS and (gerr & ERR_MASK_NO_ALERT) == 0:
                                self.joint_data[mid]["goal"] = signed32(gval)
                        if not quiet:
                            self.get_logger().info(f" -> ID {mid} 發現於 {port_name}，扭力={'ON' if te else 'OFF'}")
                    elif mid in expected:
                        with self._torque_lock:
                            self.torque_enable[mid] = 0
                        if not quiet:
                            self.get_logger().warn(f" -> ID {mid} 重連後掃描失敗")
                if not found:
                    ph.closePort()
                    self.ports[port_name] = {"ph": None, "ids": set(), "alive": False}
                    if not quiet:
                        self.get_logger().error(f"{port_name}：掃不到任何馬達")
                    continue
                self._read_lab_gains(pk, ph, found)       # 還沒在用這個 U2D2 之前讀，不會跟主迴圈搶
                if not expected:
                    self.port_expected[port_name] = set(found)
                self.ports[port_name] = {"ph": ph, "pk": pk, "gw": gw, "gw_gain": gw_gain, "gr": gr,
                                         "ids": found, "alive": True}
                for mid in found:
                    self.id_port_map[mid] = port_name
                result[port_name] = found
                miss = sorted(expected - found)
                self.get_logger().info(f"{port_name}：{sorted(found)}" + (f"（少了 {miss}）" if miss else ""))
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f"初始化 {port_name} 失敗: {type(e).__name__}: {e}")
                self.ports[port_name] = {"ph": None, "ids": set(), "alive": False}
        total = sum(len(p["ids"]) for p in self.ports.values() if p.get("alive"))
        missing = [m for m in LEG_IDS if m not in self.id_port_map]
        self.get_logger().info(f"硬體初始化完成，共連接 {total} 顆馬達。")
        if missing and not quiet:
            self.get_logger().error(f"找不到腿部馬達 {missing}（電源有開嗎？）")
        self._publish_torque_state()
        return result

    def _read_torque_enable(self, pk, ph, mid):
        value = 0
        for _ in range(3):
            try:
                v, result, error = pk.read1ByteTxRx(ph, mid, ADDR_TORQUE_ENABLE)
                if result == COMM_SUCCESS and (error & ERR_MASK_NO_ALERT) == 0:
                    value = 1 if v else 0
                    break
            except Exception:  # noqa: BLE001
                pass
        with self._torque_lock:
            self.torque_enable[mid] = value
        return value

    def _read_lab_gains(self, pk, ph, ids):
        """讀這個 U2D2 上腿部馬達目前的 P/I/D（離開 RL 模式時寫回去）。已經讀過的不重讀（RL 期間重連時不會讀到 RL 的值）。"""
        txt = []
        for mid in sorted(i for i in ids if i in LEG_JOINTS and i not in self.lab_gains):
            vals = []
            for addr in (ADDR_POS_P_GAIN, ADDR_POS_I_GAIN, ADDR_POS_D_GAIN):
                v, res, err = pk.read2ByteTxRx(ph, mid, addr)
                vals.append(v if res == COMM_SUCCESS and (err & ERR_MASK_NO_ALERT) == 0 else None)
            if None not in vals:
                self.lab_gains[mid] = tuple(vals)
            txt.append(f"{mid}:{'/'.join(str(v) for v in vals)}")
        if txt:
            self.get_logger().info("腿部目前 P/I/D（lab 模式用的值）：" + ", ".join(txt))

    def _write_gains_sync(self, gains_by_id):
        """用 GroupSyncWrite 一次寫 D/I/P（addr 80 起 6 bytes）。gains_by_id = {ID: (P, I, D)}。"""
        for port_name, port in list(self.ports.items()):
            if not port["alive"]:
                continue
            try:
                gw = port["gw_gain"]
                gw.clearParam()
                n = 0
                for mid in port["ids"]:
                    g = gains_by_id.get(mid)
                    if g is None:
                        continue
                    p, i, d = g
                    gw.addParam(mid, int(d).to_bytes(2, "little") + int(i).to_bytes(2, "little")
                                + int(p).to_bytes(2, "little"))
                    n += 1
                if n:
                    gw.txPacket()
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f"{port_name} 寫增益失敗：{type(e).__name__}: {e}")

    def _publish_torque_state(self):
        with self._torque_lock:
            data = [self.torque_enable.get(mid, 0) for mid in ALL_TARGET_IDS]
        self.torque_state_pub.publish(Int16MultiArray(data=data))

    def _publish_rl_active(self):
        self.rl_active_pub.publish(Bool(data=self.rl_mode))

    # ================================================================== 單一 Port 背景重連
    def _trigger_reconnect(self, port_name, reason=""):
        """隔離這個 U2D2，背景重掃，**掃到馬達為止**（每 RESCAN_S 秒一次）。
        原本 motor_control 的 driver 只重試一次：那一次掃不到就把空的 U2D2 當成恢復，之後再也不掃
        （12/10 實測：腿的 U2D2 斷線後腿全部消失、網頁開不了腿的扭力）。"""
        if port_name in self._reconnecting:
            return
        self._reconnecting.add(port_name)
        port = self.ports.get(port_name)
        if port:
            port["alive"] = False
            for mid in list(port.get("ids", ())):
                self.id_port_map.pop(mid, None)
        self.get_logger().error(f"❌ {port_name} 已隔離（{reason or '通訊異常'}），1 秒後開始重掃...")
        threading.Thread(target=self._reconnect_worker, args=(port_name,), daemon=True).start()

    def _reconnect_worker(self, port_name):
        try:
            ph = (self.ports.get(port_name) or {}).get("ph")
            if ph is not None:
                ph.closePort()
        except Exception:  # noqa: BLE001
            pass
        time.sleep(1.0)
        n = 0
        while rclpy.ok():
            n += 1
            try:
                found = self._init_hardware_blind(target_ports=[port_name], quiet=n > 1).get(port_name, set())
            except Exception as e:  # noqa: BLE001
                found = set()
                self.get_logger().error(f"重掃 {port_name} 失敗: {type(e).__name__}: {e}")
            if found:
                miss = sorted(self.port_expected.get(port_name, set()) - found)
                self.get_logger().info(f"✅ {port_name} 恢復 {len(found)} 顆馬達（第 {n} 次）"
                                       + (f"，還少 {miss}（要重開 driver 才會再找）" if miss else ""))
                break
            if n == 1 or n % 15 == 0:
                self.get_logger().warn(f"⏳ {port_name} 還是掃不到馬達（第 {n} 次），之後每 {RESCAN_S:g} 秒自動再試")
            time.sleep(RESCAN_S)
        self._reconnecting.discard(port_name)

    # ================================================================== 模式切換
    def _leg_present_rad(self, mid):
        pres = self.joint_data[mid]["present"]
        return None if pres is None else tick_to_rad(mid, pres)

    def _enter_rl(self):
        """腿交給 RL：目標 = lab 模式目前的目標（扭力開著）或目前位置；Profile 0；增益寫 RL 用的值。
        已經在 RL 模式又收到 True（例如 rl_policy 重開）→ 用目前位置（lab 的目標在 RL 期間沒更新，是舊值）。"""
        for mid in LEG_IDS:
            with self._torque_lock:
                on = self.torque_enable.get(mid, 0)
            jd = self.joint_data[mid]
            src = jd["goal"] if (on and not self.rl_mode and jd["goal"] is not None) else jd["present"]
            self.rl_goal[mid] = None if src is None else tick_to_rad(mid, src)
            self.rl_cmd[mid] = None
        if self.rl_gains[0] >= 0:
            self._write_gains_sync({mid: self.rl_gains for mid in LEG_IDS})
        was = self.rl_mode
        self.rl_mode = True
        self._written_since_read = False
        if not was:
            self._publish_rl_active()
            self.get_logger().info(f"腿 → RL 模式（P/I/D {self.rl_gains[0]}/{self.rl_gains[1]}/{self.rl_gains[2]}、"
                                   "Profile 0；/joint_commands 裡腿的指令會被忽略）")

    def _exit_rl(self, reason):
        """腿交回 lab：目標 = 目前位置（不會跳）、Profile 0、增益寫回開機時的值。"""
        if not self.rl_mode:
            return
        self.rl_mode = False
        for mid in LEG_IDS:
            jd = self.joint_data[mid]
            jd["goal"], jd["velocity"], jd["accel"] = jd["present"], 0, 0
            self.rl_cmd[mid] = None
        if self.lab_gains:
            self._write_gains_sync(self.lab_gains)
        self._publish_rl_active()
        self.get_logger().warn(f"腿 → lab 模式（{reason}）；增益寫回開機時的值")

    # ================================================================== 原本 driver 的回呼
    def _command_cb(self, msg: JointState):
        t_recv = time.perf_counter()
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp_ns > 0:
            age_ms = (self.get_clock().now().nanoseconds - stamp_ns) / 1e6
            if -1000.0 < age_ms < 10000.0:
                self._st_cmd_age.add(age_ms)
        if self._cmd_pending_t is None:
            self._cmd_pending_t = t_recv
        for i, name in enumerate(msg.name):
            try:
                mid = int(name)
                target_pos = int(msg.position[i])
                target_vel = int(msg.velocity[i]) if len(msg.velocity) > i else 0
            except (ValueError, IndexError):
                continue
            if self.rl_mode and mid in LEG_JOINTS:
                self._log["ignored_leg_cmds"] += 1          # RL 模式：腿不聽 /joint_commands
                continue
            if mid in self.id_port_map:
                self.joint_data[mid]["goal"] = target_pos
                self.joint_data[mid]["velocity"] = target_vel

    def _head_cb(self, msg: HeadPackage):
        real_id = self.head_map.get(msg.id)
        if real_id and real_id in self.id_port_map:
            try:
                self.joint_data[real_id]["goal"] = int(msg.position)
                self.joint_data[real_id]["velocity"] = int(msg.speed)
                if hasattr(msg, "acceleration"):
                    self.joint_data[real_id]["accel"] = int(msg.acceleration)
            except ValueError:
                self.get_logger().warn("頭部指令數值轉換失敗")

    def _latency_ping_cb(self, msg: String):
        t_robot = time.time()
        try:
            d = json.loads(msg.data)
            if not isinstance(d, dict):
                return
        except Exception:  # noqa: BLE001
            return
        d["t_robot"] = t_robot
        self.latency_pong_pub.publish(String(data=json.dumps(d)))

    def _publish_motor_timing(self):
        ports = {}
        for name, st in self._st_ports.items():
            if (self.ports.get(name) or {}).get("alive"):
                ports[name] = {"write": st["write"].take(), "read": st["read"].take(), "fail": st["fail"]}
            st["fail"] = 0
        d = {"cmd_age": self._st_cmd_age.take(), "cmd_wait": self._st_cmd_wait.take(),
             "loop_period": self._st_loop_period.take(), "loop_busy": self._st_loop_busy.take(),
             "ports": ports, "sim": False, "rl_mode": self.rl_mode}
        self.motor_timing_pub.publish(String(data=json.dumps(d)))

    def _set_torque(self, ids, state, retries=3):
        """寫 Torque Enable；成功的才更新 torque_enable。回傳失敗的 ID。"""
        bad, offline = [], []
        for mid in ids:
            port = self.ports.get(self.id_port_map.get(mid, ""))
            if not port or not port["alive"]:
                offline.append(mid)
                continue
            ok, last = False, None
            for _ in range(retries):
                try:
                    res, err = port["pk"].write1ByteTxRx(port["ph"], mid, ADDR_TORQUE_ENABLE, state)
                    last = (res, err)
                    if res == COMM_SUCCESS and (err & ERR_MASK_NO_ALERT) == 0:
                        ok = True
                        break                                # 成功就不再重送（原本 driver 固定送 3 次）
                except Exception:  # noqa: BLE001
                    pass
            if ok:
                with self._torque_lock:
                    self.torque_enable[mid] = 1 if state else 0
            else:
                bad.append(mid)
                self.get_logger().warn(f"ID {mid} 扭力寫入未確認成功，狀態維持原值 (result/error={last})")
        if offline:
            down = sorted(p for p, v in self.ports.items() if not v.get("alive"))
            self.get_logger().error(f"ID {offline} 不在線，沒有寫扭力（斷線中的 U2D2：{down or '無'}）")
        return bad + offline

    def _torque_cb(self, msg: Int16MultiArray):
        """/set_torque [ID(0 = 全部), state]。碰到腿 → 先離開 RL 模式（人接手）。"""
        if len(msg.data) < 2:
            return
        target_id, state = int(msg.data[0]), int(msg.data[1])
        ids = ALL_TARGET_IDS if target_id == 0 else [target_id]
        self.get_logger().info(f"{'全體' if target_id == 0 else ''}扭力: ID={target_id}, State={state}")
        if self.rl_mode and any(mid in LEG_JOINTS for mid in ids):
            self._exit_rl(f"收到 /set_torque [{target_id}, {state}]")
        t0 = time.perf_counter()
        if state == 1:
            for mid in ids:
                self.joint_data[mid]["goal"] = self.joint_data[mid]["present"]
            # 先把「目標 = 目前位置」寫進馬達再開扭力：關扭力期間 Goal Position 暫存器可能是很久以前的值，
            # 原本 driver 是開扭力後下一圈才寫，中間最多 20 ms 會往舊目標衝
            self._write_ports(advance_rl=False)
        self._set_torque(ids, state)
        self.get_logger().info(f"扭力寫入花了 {(time.perf_counter() - t0) * 1000:.0f} ms")
        self._publish_torque_state()

    # ================================================================== RL 回呼
    def _rl_cmd_cb(self, msg: JointState):
        if not self.rl_mode:
            return                                          # lab 模式：不理 RL 指令
        for name, p in zip(msg.name, msg.position):
            mid = NAME_TO_ID.get(name)
            if mid is not None and math.isfinite(p):
                self.rl_cmd[mid] = float(p)
        self.last_rl_cmd_time = time.monotonic()
        if self.write_on_command and any(self.torque_enable.get(m, 0) for m in LEG_IDS):
            t0 = time.perf_counter()
            self._write_ports(legs_only=True)
            self._log["write"].append((time.perf_counter() - t0) * 1000.0)
            self._written_since_read = True
            self._log["cb_writes"] += 1

    def _rl_torque_cb(self, msg: Bool):
        t0 = time.perf_counter()
        if msg.data:
            self._enter_rl()
            self._write_ports(legs_only=True)               # 先寫目標（= 目前位置）再開扭力，不會往舊目標衝
            bad = self._set_torque(LEG_IDS, 1)
            what = "ON"
        else:
            if not self.rl_mode:
                self.get_logger().info("收到 /rl/torque False，但腿不在 RL 模式 → 不動作（腿已交回 lab）")
                return
            bad = self._set_torque(LEG_IDS, 0)
            self._exit_rl("/rl/torque False")
            what = "OFF"
        self._publish_torque_state()
        self.get_logger().info(f"腿扭力 {what}（花了 {(time.perf_counter() - t0) * 1000:.0f} ms）"
                               + (f"，失敗 {bad}" if bad else ""))

    # ================================================================== RL 安全處理
    def _rl_safe_goal(self, mid):
        """收到的指令 → 實際目標：逾時停住、夾在關節範圍內、限制每圈變化量。"""
        cur = self.rl_goal[mid] if self.rl_goal[mid] is not None else self._leg_present_rad(mid)
        if cur is None:
            return None
        target = self.rl_cmd[mid]
        if target is None or time.monotonic() - self.last_rl_cmd_time > self.cmd_timeout:
            return cur
        _, _, _, lo, hi = LEG_JOINTS[mid]
        target = min(max(target, lo), hi)
        return cur + min(max(target - cur, -self.max_step), self.max_step)

    # ================================================================== 寫入
    def _write_ports(self, legs_only=False, advance_rl=True):
        """每個 Port 一個 GroupSyncWrite（加速度 + 速度 + 目標，12 bytes）。
        legs_only=True：只寫 RL 模式的腿（指令回呼用）。
        advance_rl=False：RL 腿只重寫目前目標、不往指令推進（/set_torque 開扭力前的預寫用，避免一圈推兩步）。"""
        # 這一圈回呼已經寫過 → 迴圈不再往前推一步
        step_rl = advance_rl and (not self._written_since_read or legs_only)
        for port_name, port in list(self.ports.items()):
            if not port["alive"]:
                continue
            st = self._st_ports.setdefault(port_name, {"write": _Stat(), "read": _Stat(), "fail": 0})
            try:
                gw = port["gw"]
                gw.clearParam()
                n = 0
                for mid in port["ids"]:
                    if mid not in self.id_port_map:
                        continue
                    if self.rl_mode and mid in LEG_JOINTS:
                        g = self._rl_safe_goal(mid) if step_rl else self.rl_goal[mid]
                        if g is None:
                            continue
                        self.rl_goal[mid] = g
                        goal, vel, acc = max(0, min(4095, rad_to_tick(mid, g))), 0, 0
                    elif legs_only:
                        continue
                    else:
                        jd = self.joint_data[mid]
                        if jd["goal"] is None:
                            continue
                        goal = max(0, min(4096, jd["goal"]))
                        vel = max(0, min(1023, jd["velocity"]))
                        acc = max(0, min(32767, jd["accel"]))
                    gw.addParam(mid, int(acc).to_bytes(4, "little", signed=True)
                                + int(vel).to_bytes(4, "little", signed=True)
                                + int(goal).to_bytes(4, "little", signed=True))
                    n += 1
                if n:
                    t0 = time.perf_counter()
                    gw.txPacket()
                    st["write"].add((time.perf_counter() - t0) * 1000.0)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f"❌ {port_name} 寫入異常: {type(e).__name__}: {e}")
                self._trigger_reconnect(port_name, f"寫入異常 {type(e).__name__}")

    # ================================================================== 主迴圈：讀 → 寫 → 發布
    def _control_loop(self):
        t0 = time.perf_counter()
        if self._last_loop_t is not None:
            self._st_loop_period.add((t0 - self._last_loop_t) * 1000.0)
            self._log["period"].append((t0 - self._last_loop_t) * 1000.0)
        self._last_loop_t = t0
        addr, length = self._get_read_params()
        read_cur = self.read_current

        # 1. 先讀：這個 U2D2 上一次的寫入早已傳完，不用等
        for port_name, port in list(self.ports.items()):
            if not port["alive"]:
                continue
            st = self._st_ports.setdefault(port_name, {"write": _Stat(), "read": _Stat(), "fail": 0})
            try:
                gr = port["gr"]
                tr = time.perf_counter()
                rx = gr.txRxPacket()
                st["read"].add((time.perf_counter() - tr) * 1000.0)
                if rx != COMM_SUCCESS:
                    st["fail"] += 1
                    self._log["read_fail"] += 1
                now_m = time.monotonic()
                for mid in port["ids"]:
                    if mid not in self.id_port_map or not gr.isAvailable(mid, addr, length):
                        continue
                    jd = self.joint_data[mid]
                    jd["present"] = signed32(gr.getData(mid, ADDR_PRESENT_POSITION, 4))
                    jd["present_vel"] = signed32(gr.getData(mid, ADDR_PRESENT_VELOCITY, 4))
                    if read_cur:
                        jd["present_cur"] = signed16(gr.getData(mid, ADDR_PRESENT_CURRENT, 2))
                    if jd["goal"] is None:
                        jd["goal"] = jd["present"]
                    self.stamp[mid] = now_m
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f"❌ {port_name} 讀取異常: {type(e).__name__}: {e}")
                self._trigger_reconnect(port_name, f"讀取異常 {type(e).__name__}")
        t_read = time.perf_counter()
        self._log["read"].append((t_read - t0) * 1000.0)

        # 2. 後寫：全身（RL 模式的腿用 RL 目標）
        if self._cmd_pending_t is not None:
            self._st_cmd_wait.add((t_read - self._cmd_pending_t) * 1000.0)
            self._cmd_pending_t = None
        self._write_ports()
        self._written_since_read = False
        self._log["write"].append((time.perf_counter() - t_read) * 1000.0)

        # 3. 發布（無論哪個 Port 壞掉都照常發布）
        now = self.get_clock().now().to_msg()
        ids = sorted(self.joint_data.keys())
        names = [str(i) for i in ids]
        jd = self.joint_data
        pos_msg = JointState(name=names, position=[
            float(jd[i]["present"]) if jd[i]["present"] is not None else 0.0 for i in ids])
        vel_msg = JointState(name=names, velocity=[float(jd[i]["present_vel"]) for i in ids])
        cur_msg = JointState(name=names, effort=[float(jd[i]["present_cur"]) for i in ids])
        for m, pub in ((pos_msg, self.joint_pub), (vel_msg, self.vel_pub), (cur_msg, self.cur_pub)):
            m.header.stamp = now
            pub.publish(m)
        self._publish_rl_states(now)
        busy = (time.perf_counter() - t0) * 1000.0
        self._st_loop_busy.add(busy)
        self._log["loop"].append(busy)
        self._print_stats()

    def _publish_rl_states(self, stamp):
        """腿 12 顆 [rad, rad/s]：只發 0.1 秒內讀取成功的。"""
        now_m = time.monotonic()
        fresh = [mid for mid in LEG_IDS if now_m - self.stamp[mid] <= 0.1 and self.joint_data[mid]["present"] is not None]
        stale = [mid for mid in LEG_IDS if mid not in fresh]
        if stale:
            self.get_logger().error(f"腿部馬達 {stale} 讀不到資料（電源？序列埠被別的程式占用？）",
                                    throttle_duration_sec=1.0 if self.rl_mode else 10.0)
        msg = JointState()
        msg.header.stamp = stamp
        msg.name = [LEG_JOINTS[mid][0] for mid in fresh]
        msg.position = [tick_to_rad(mid, self.joint_data[mid]["present"]) for mid in fresh]
        msg.velocity = [self.joint_data[mid]["present_vel"] * VEL_UNIT_RAD_S * LEG_JOINTS[mid][2] for mid in fresh]
        self.rl_state_pub.publish(msg)

    def _print_stats(self):
        now = time.monotonic()
        if self.stats_period <= 0 or now - self._last_stats < self.stats_period:
            return
        L = self._log

        def avg_max(xs):
            xs = xs or [0.0]
            return sum(xs) / len(xs), max(xs)
        lp, rd, wr, pe = avg_max(L["loop"]), avg_max(L["read"]), avg_max(L["write"]), avg_max(L["period"])
        self.get_logger().info(
            f"[loop {'RL' if self.rl_mode else 'lab'}] 平均 {lp[0]:.1f} / 最長 {lp[1]:.1f} ms（{len(L['loop'])} 圈）"
            f"｜讀 {rd[0]:.1f} / {rd[1]:.1f}｜寫 {wr[0]:.1f} / {wr[1]:.1f}｜週期 {pe[0]:.1f} / {pe[1]:.1f} ms"
            f"｜讀取失敗 {L['read_fail']}｜RL 回呼寫入 {L['cb_writes']}｜忽略的腿部 /joint_commands {L['ignored_leg_cmds']}"
            + (f"｜⚠️ 斷線重掃中 {sorted(self._reconnecting)}" if self._reconnecting else ""))
        for k in ("loop", "read", "write", "period"):
            L[k].clear()
        L["read_fail"] = L["cb_writes"] = L["ignored_leg_cmds"] = 0
        self._last_stats = now

    def shutdown(self):
        for port in self.ports.values():
            try:
                port["ph"].closePort()
            except Exception:  # noqa: BLE001
                pass


def main(args=None):
    rclpy.init(args=args)
    node = RLDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
