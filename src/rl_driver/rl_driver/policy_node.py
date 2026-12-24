#!/usr/bin/env python3
"""rl_policy：在實機上跑 v6.x 策略。馬達交給同套件的 rl_driver_node（你原本寫的 driver），這支只管
   「收到關節狀態 → 取最新 IMU → 策略推論 → 送目標角度」。

節拍：rl_driver_node 每 20 ms 讀一次馬達、發布 /rl/joint_states；這支每收到一則就跑一次策略（所以跟馬達讀取同步），
算完馬上發 /rl/joint_command，driver 收到就立刻寫給馬達（write_on_command），不用等下一圈。

啟動（機器人上；取代 usb_cam camera.launch.py，網頁 / motion / 頭照常可用，腿 enable 之後才交給策略）：
    ros2 launch rl_driver rl_policy.launch.py           # 完整系統 + rl_driver_node（全身版，名稱 dynamixel_driver）+ rl_policy

操作：
    ros2 topic pub --once /rl/enable std_msgs/msg/Bool "{data: true}"     # 開扭力，3 秒移到站姿
    ros2 topic pub --once /rl/go     std_msgs/msg/Bool "{data: true}"     # 開始跑策略（原地站立模式）
    ros2 topic pub -r 10 /rl/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"           # 直走
    ros2 topic pub -r 10 /rl/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.2}}"           # 原地轉
    （cmd_vel 要持續發，超過 0.5 秒沒收到就自動變成站立）
    ros2 topic pub --once /rl/go     std_msgs/msg/Bool "{data: false}"    # 停下來回站姿
    ros2 topic pub --once /rl/enable std_msgs/msg/Bool "{data: false}"    # ⚠️ 關扭力，腿會軟掉
    ros2 topic echo /rl/status

Topics
  訂閱  /rl/joint_states        sensor_msgs/JointState  rl_driver_node 發布的 12 顆角度 / 角速度 [rad, rad/s]
  訂閱  /package/sensorpackage  tku_msgs/SensorPackage  IMU（四元數、加速度、角速度）
  訂閱  /rl/enable              std_msgs/Bool        True = 開扭力並移到站姿；False = 關扭力
  訂閱  /rl/go                  std_msgs/Bool        True = 跑策略；False = 停下回站姿
  訂閱  /rl/cmd_vel             geometry_msgs/Twist  linear.x = 前進（負 = 後退）、linear.y = 往左平移、angular.z = 左轉
                                                     （會整理到訓練範圍；v6.4 三個可以任意組合，v6.3 以前只用 x、z）
  發布  /rl/joint_command       sensor_msgs/JointState  目標角度 [rad] → rl_driver_node
  發布  /rl/torque              std_msgs/Bool        開 / 關扭力 → rl_driver_node
  發布  /rl/status              std_msgs/String      狀態文字（2 Hz）
  訂閱  /rl/lift_height         std_msgs/Float32     抬腳高度 [cm]（只有 v6.3 模型有效，夾在 2~5 cm；預設 = yaml lift_height_cm）
  訂閱  /rl/params              std_msgs/String      12/14：網頁 Parameter 的 Send，JSON {"lift_height_cm": 3.5}
                                                     收到後：套用 → 終端機印出全部參數 → 存到 runtime_params_file（下次啟動讀回）
                                                     ⚠ 指令上限 cmd_limit 不能從這裡改（避免不熟系統的人從網頁改），只能改 rl_driver.yaml 再重開
  發布  /rl/params_state        std_msgs/String      12/14：目前生效的參數 JSON（每秒一次 + 改完馬上發），網頁讀來顯示 / 夾速度輸入
  訂閱  /rl/active              std_msgs/Bool        rl_driver_node 的腿是不是 RL 模式（latched）；True → False（網頁按扭力等，
                                                     腿被交回 lab）→ 這支自己回 IDLE（12/10 全身版 driver）
每次 enable 會在 log_dir 開一個新的 csv，存每一圈的時間、觀測、動作、目標。
"""

from __future__ import annotations

import gc
import json
import os
import time

import yaml

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String
from tku_msgs.msg import SensorPackage

from . import kid_policy_core as core
from .controller import DEFAULTS, IDLE, RLController
from .imu import ImuProcessor
from .robot_config import JointLimits
from .run_logger import RunLogger


def _share_dir():
    try:
        from ament_index_python.packages import get_package_share_directory  # noqa: PLC0415
        return get_package_share_directory("rl_driver")
    except Exception:  # noqa: BLE001
        return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class RLPolicyNode(Node):
    def __init__(self):
        super().__init__("rl_policy")
        P = self.declare_parameter
        P("model", "v6_2_model_11450.onnx")
        P("imu_axes", "+x,-y,-z")
        P("quat_convention", "sensor_to_world")
        P("imu_trim_deg", [0.0, 0.0])
        P("log_dir", "~/rl_logs")
        P("runtime_params_file", "~/rl_logs/rl_runtime_params.yaml")   # 12/14：網頁 Send 的參數（抬腳高度）存這裡
        P("load_runtime_params", True)                                   # 12/14：啟動時讀回上次存的參數
        P("stats_period_s", 5.0)
        for k, v in DEFAULTS.items():
            P(k, list(v) if isinstance(v, tuple) else v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731

        model = os.path.expanduser(g("model"))
        if not os.path.isabs(model):
            model = os.path.join(_share_dir(), "models", model)
        if not os.path.isfile(model):
            raise FileNotFoundError(f"找不到策略檔：{model}")
        params = {k: (tuple(g(k)) if isinstance(DEFAULTS[k], tuple) else g(k)) for k in DEFAULTS}
        self.ctrl = RLController(model, JointLimits(), params, log=self.get_logger().info)
        self.imu = ImuProcessor(g("imu_axes"), g("quat_convention"), tuple(g("imu_trim_deg")))
        self.model_name = os.path.basename(model)
        self.imu_trim = tuple(g("imu_trim_deg"))
        self.params_file = os.path.expanduser(g("runtime_params_file"))
        self.params_saved_at = None
        self.log_dir = g("log_dir")
        self.stats_period = float(g("stats_period_s"))
        self.idx = {n: i for i, n in enumerate(core.LEG_JOINTS)}

        self.create_subscription(JointState, "/rl/joint_states", self._js_cb, 10)
        self.create_subscription(SensorPackage, "/package/sensorpackage", self.imu.update, 20)
        self.create_subscription(Bool, "/rl/enable", lambda m: self.ctrl.request_enable(m.data), 10)
        self.create_subscription(Bool, "/rl/go", lambda m: self.ctrl.request_go(m.data), 10)
        self.create_subscription(Float32, "/rl/lift_height", self._lift_cb, 10)
        self.create_subscription(String, "/rl/params", self._params_cb, 10)
        self.pub_params = self.create_publisher(String, "/rl/params_state", 10)
        self.create_timer(1.0, self._publish_params)             # rosbridge 不一定補 latched，每秒重發
        self.create_subscription(Twist, "/rl/cmd_vel",
                                 lambda m: self.ctrl.set_cmd(m.linear.x, m.angular.z, time.monotonic(), vy=m.linear.y), 10)
        self._driver_active = None
        self.create_subscription(Bool, "/rl/active", self._active_cb,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub_cmd = self.create_publisher(JointState, "/rl/joint_command", 10)
        self.pub_torque = self.create_publisher(Bool, "/rl/torque", 10)
        self.pub_status = self.create_publisher(String, "/rl/status", 10)
        self.create_timer(0.05, self._watchdog)                  # 20 Hz：關節狀態斷掉時也要能觸發保護
        self.create_timer(0.5, lambda: self.pub_status.publish(String(data=self.ctrl.status_text())))

        self.q = np.full(12, np.nan)
        self.dq = np.zeros(12)
        self.t_joint = np.full(12, -np.inf)      # 每個關節最後一次收到的時間
        self.t_last_js = None
        self.logger_run = None
        self.st = dict(compute=[], period=[], age=[])
        self.t_stats = time.monotonic()
        # 12/09：站姿時整個行程停過 328 ms（關節、IMU、計時器都沒跑）。
        # 1) 長期存在的物件移出垃圾回收的掃描範圍，減少回收時的停頓；
        # 2) 記錄每次垃圾回收花多久、回呼之間的空檔，下次再停就知道是不是這個原因。
        gc.collect()
        gc.freeze()
        self._gc_t0 = None
        self._gc_slow = []
        gc.callbacks.append(self._gc_cb)
        self.get_logger().info(f"策略：{model}")
        if g("load_runtime_params"):
            self._load_params()
        self._print_params("啟動時的參數")
        self.get_logger().info("就緒。等 /rl/joint_states（rl_driver_node）和 IMU；送 /rl/enable true 開始。")

    # ------------------------------------------------------------------ 每收到一則關節狀態跑一次
    def _gc_cb(self, phase, info):
        if phase == "start":
            self._gc_t0 = time.perf_counter()
        elif self._gc_t0 is not None:
            ms = (time.perf_counter() - self._gc_t0) * 1000.0
            if ms > 10.0:
                self._gc_slow.append((info.get("generation"), ms))

    def _lift_cb(self, msg: Float32):
        if not self.ctrl.policy.has_lift:
            self.get_logger().warn("這個模型（47 維）沒有抬腳高度指令，/rl/lift_height 忽略", throttle_duration_sec=5.0)
            return
        self._apply_params({"lift_height_cm": float(msg.data)}, "/rl/lift_height", save=True)

    # ------------------------------------------------------------------ 參數（12/14：網頁 Parameter → 印出 + 存檔 + 下次讀回）
    def _params_cb(self, msg: String):
        try:
            d = json.loads(msg.data)
            if not isinstance(d, dict):
                raise ValueError("要是 JSON 物件")
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"/rl/params 格式不對（{e}）：{msg.data!r}")
            return
        self._apply_params(d, "網頁 /rl/params", save=True)

    def _apply_params(self, d: dict, source: str, save: bool, announce: bool = True):
        """套用參數（只認 lift_height_cm）→ 印出全部 → 存檔 → 發 /rl/params_state。
        指令上限 cmd_limit 只能從 rl_driver.yaml 改（12/14 決定：網頁 / topic 不能改，避免第一次用的人不了解系統就改）。"""
        notes = []
        if "lift_height_cm" in d and d["lift_height_cm"] is not None:
            want = float(d["lift_height_cm"])
            if self.ctrl.policy.has_lift:
                cm = self.ctrl.set_lift_height_cm(want)
                if abs(cm - want) > 1e-3:
                    notes.append(f"抬腳高度 {want:g} 超出 2~5 cm，用 {cm:.1f}")
            else:
                notes.append("這個模型（47 維）沒有抬腳高度，忽略")
        if d.get("cmd_limit") is not None:
            notes.append(f"指令上限不能從「{source}」改（收到 {d['cmd_limit']}，忽略）；要改請改 rl_driver.yaml 的 cmd_limit，再重開 rl_policy")
        for n in notes:
            self.get_logger().warn(f"[參數] {n}")
        if save:
            self._save_params()
        if announce:
            self._print_params(f"參數已更新（來源：{source}）")
            self._publish_params()

    def _params_state(self) -> dict:
        c = self.ctrl
        sp = c.train_cmd_spec()
        from .controller import CMD_HARD_LIMIT  # noqa: PLC0415
        return dict(
            model=self.model_name, cmd_range=c.policy.cmd_range,
            has_lift=bool(c.policy.has_lift), lift_height_cm=round(c.policy.lift_height * 100.0, 2),
            cmd_limit=list(c.p["cmd_limit"]),
            cmd_limit_eff=list(c.cmd_limits()) if sp else None,
            train_min=list(sp["min"]) if sp else None, train_max=list(sp["max"]) if sp else None,
            hard_limit=list(CMD_HARD_LIMIT), file=self.params_file, saved_at=self.params_saved_at,
        )

    def _publish_params(self):
        self.pub_params.publish(String(data=json.dumps(self._params_state(), ensure_ascii=False)))

    def _print_params(self, title: str):
        s, c = self._params_state(), self.ctrl
        L = [f"===== {title} =====",
             f"  模型          {s['model']}（指令範圍 {s['cmd_range']}，{c.policy.cmd_range_source}）"]
        L.append(f"  抬腳高度      {s['lift_height_cm']:.1f} cm（可設 2~5 cm）" if s["has_lift"] else "  抬腳高度      （這個模型沒有）")
        if s["cmd_limit_eff"]:
            parts = []
            for n, lim, hi, raw in zip(("vx", "vy", "wz"), s["cmd_limit_eff"], s["train_max"], s["cmd_limit"]):
                tag = "= 訓練最大值" if abs(lim - hi) < 1e-9 else (f"訓練 {hi:.2f}，⚠ 超出訓練範圍" if lim > hi else f"訓練 {hi:.2f}，比訓練小")
                parts.append(f"{n} ±{lim:.2f}（{tag}）")
            L.append("  指令上限      " + "  ".join(parts))
            L.append(f"  指令最小值    {' / '.join(f'{v:.2f}' for v in s['train_min'])}（小於一半當 0）"
                     f"｜上限改 rl_driver.yaml 的 cmd_limit（重開 rl_policy 生效，最多 {' / '.join(f'{v:.2f}' for v in s['hard_limit'])}）")
        else:
            L.append("  指令上限      （v6.3 以前的模型：用 yaml walk_vx_* / turn_wz_*）")
        L.append(f"  其他（yaml）  imu_trim {list(self.imu_trim)}°、max_tilt {c.p['max_tilt_deg']:.0f}°、"
                 f"gravity_ref {c.p['gravity_ref']}、cmd_timeout {c.p['cmd_timeout_s']:.1f} s")
        L.append(f"  存檔          {s['file']}" + (f"（{s['saved_at']} 存的，下次啟動讀回）" if s["saved_at"] else "（還沒存過）"))
        self.get_logger().info("\n".join(L))

    def _save_params(self):
        s = self._params_state()
        self.params_saved_at = time.strftime("%Y-%m-%d %H:%M:%S")
        text = ("# rl_policy 執行中改的參數（網頁 Parameter → Send 或 /rl/params），rl_policy 啟動時會讀回來\n"
                "# 刪掉這個檔案 = 回到 rl_driver.yaml 的設定；yaml 的 load_runtime_params: false = 不讀這個檔案\n"
                "# 指令上限不存在這裡：只看 rl_driver.yaml 的 cmd_limit\n"
                f"saved_at: \"{self.params_saved_at}\"\n"
                f"model: \"{s['model']}\"\n"
                f"lift_height_cm: {s['lift_height_cm']}\n")
        try:
            os.makedirs(os.path.dirname(self.params_file) or ".", exist_ok=True)
            tmp = self.params_file + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                f.write(text)
            os.replace(tmp, self.params_file)
        except OSError as e:
            self.params_saved_at = None
            self.get_logger().error(f"[參數] 存檔失敗 {self.params_file}：{e}")

    def _load_params(self):
        if not os.path.isfile(self.params_file):
            self.get_logger().info(f"[參數] 沒有上次存的參數（{self.params_file}），用 rl_driver.yaml 的設定")
            return
        try:
            with open(self.params_file, encoding="utf-8") as f:
                d = yaml.safe_load(f) or {}
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"[參數] 讀不到 {self.params_file}（{e}），用 rl_driver.yaml 的設定")
            return
        self.params_saved_at = d.get("saved_at")
        if d.get("model") and d["model"] != self.model_name:
            self.get_logger().warn(f"[參數] 上次存的參數是模型 {d['model']} 用的，現在是 {self.model_name}（照樣套用，請確認上限）")
        self.get_logger().info(f"[參數] 讀回上次存的參數：{self.params_file}（{self.params_saved_at}）")
        d.pop("cmd_limit", None)      # 舊版存檔可能有上限：不讀（上限只看 yaml）
        self._apply_params(d, "上次存的檔案", save=False, announce=False)   # 啟動時 __init__ 會再印一次全部

    def _active_cb(self, msg: Bool):
        """driver 把腿交回 lab（True → False）→ 策略回 IDLE。只看「變化」：剛 enable 時 driver 還沒切過去的舊 False 不算。"""
        was, self._driver_active = self._driver_active, bool(msg.data)
        if was and not msg.data and self.ctrl.state != IDLE:
            self.get_logger().warn(f"rl_driver 已把腿交回 lab 模式（狀態 {self.ctrl.state}）→ 停止策略、回 IDLE")
            self.ctrl.request_enable(False)

    def _js_cb(self, msg: JointState):
        t0 = time.monotonic()
        if self.t_last_js is not None and t0 - self.t_last_js > 0.06:
            gap = (t0 - self.t_last_js) * 1000.0
            gcs = ", ".join(f"第{g}代 {ms:.0f} ms" for g, ms in self._gc_slow) or "無"
            self.get_logger().warn(f"[policy] 兩次關節資料間隔 {gap:.0f} ms（這段時間的慢垃圾回收：{gcs}；"
                                   f"IMU 最後新資料 {self.imu.age(t0) * 1000:.0f} ms 前）")
        self._gc_slow.clear()
        for name, p, v in zip(msg.name, msg.position, msg.velocity):
            i = self.idx.get(name)
            if i is not None:
                self.q[i], self.dq[i], self.t_joint[i] = p, v, t0
        period = None if self.t_last_js is None else (t0 - self.t_last_js) * 1000.0
        self.t_last_js = t0
        self._step(t0, period)

    def _watchdog(self):
        now = time.monotonic()
        if self.ctrl.state != IDLE and now - self.t_joint.min() > self.ctrl.p["joint_timeout_s"]:
            self._step(now, None)                 # controller 會看到 joint_age 太大 → FAULT

    def _step(self, t0, period):
        joint_age = float(t0 - self.t_joint.min())
        q = None if np.any(np.isnan(self.q)) else self.q.copy()
        out = self.ctrl.tick(t0, q, self.dq.copy(), joint_age, self.imu)
        for a in out["actions"]:
            self._do_action(a)
        if out["goal"] is not None and self.ctrl.state != IDLE:
            cmd = JointState(name=list(core.LEG_JOINTS), position=[float(x) for x in out["goal"]])
            cmd.header.stamp = self.get_clock().now().to_msg()
            self.pub_cmd.publish(cmd)
        compute_ms = (time.monotonic() - t0) * 1000.0
        if self.logger_run is not None:
            self.logger_run.add(self.ctrl.last, dict(loop=compute_ms, period=period))
        self._stats(t0, compute_ms, period)

    def _do_action(self, a):
        if a == "torque_on":
            self.pub_torque.publish(Bool(data=True))
            if self.logger_run is None:
                self.logger_run = RunLogger(self.log_dir, self.ctrl.policy.obs_dim)
                self.get_logger().info(f"記錄檔：{self.logger_run.path}")
        elif a == "torque_off":
            self.pub_torque.publish(Bool(data=False))
            if self.logger_run is not None:
                self.logger_run.close()
                self.get_logger().info(f"記錄檔存好了：{self.logger_run.path}")
                self.logger_run = None

    def _stats(self, t0, compute_ms, period):
        self.st["compute"].append(compute_ms)
        if period is not None:
            self.st["period"].append(period)
        if self.stats_period > 0 and t0 - self.t_stats >= self.stats_period:
            dt = t0 - self.t_stats
            n_msg, n_fresh = self.imu.stats_and_reset()
            per = np.array(self.st["period"]) if self.st["period"] else np.array([np.nan])
            self.get_logger().info(
                f"[policy] 推論 平均 {np.mean(self.st['compute']):.1f} / 最長 {np.max(self.st['compute']):.1f} ms"
                f"｜/rl/joint_states 間隔 平均 {np.nanmean(per):.1f} / 最長 {np.nanmax(per):.1f} ms"
                f"｜IMU 訊息 {n_msg / dt:.0f} Hz、實際新資料 {n_fresh / dt:.0f} Hz"
                + (f"｜記錄丟了 {self.logger_run.dropped} 列" if self.logger_run and self.logger_run.dropped else ""))
            self.st = dict(compute=[], period=[], age=[])
            self.t_stats = t0

    def shutdown(self):
        if self.logger_run is not None:
            self.logger_run.close()


def main(args=None):
    rclpy.init(args=args)
    node = RLPolicyNode()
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
