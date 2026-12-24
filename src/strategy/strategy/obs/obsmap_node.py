#!/usr/bin/env python3
# coding=utf-8
"""obsmap ROS 2 節點：即時地圖。跟 obs.py 平行跑，不送任何控制指令。

訂閱
  /processed_image            sensor_msgs/Image bgr8 320x240（image.py 色模輸出）
  /joint_states               頭部 "22"(pan)、"23"(tilt) 實際刻度
  /Head_Topic                 頭部目標刻度（判斷頭還在不在轉）
  /package/sensorpackage      IMU roll/pitch/yaw（度）
  /ChangeContinuousValue_Topic 步態指令 x/y（換算前進距離）
  /ContinousMode_Topic        步態開(1)/關(0)：關 = 站著 → 畫面先存起來，步態一開就合併比對、寫地圖
  /Zoom_In_Topic              數位縮放
  /walking_params (String JSON) walking_node 目前的步態參數 → 取 period_t（沒收到就用參數 period_t_ms）
  /obs_map/reset (Bool)       清空地圖、目前位置當原點（開跑前送一次）；步態關著時順便把 IMU roll/pitch 對齊標定基準
                              （imu_rebase；2026-12-21 同樣站姿 201，IMU pitch 讀 -16.9，12-18 標定時 -12.6）
  /obs_map/end_scan (Bool)    策略想在不開步態的情況下結束一次掃描時送 True

發布
  /obs_map/image   俯視圖（瀏覽器 http://<IP>:8080/stream?topic=/obs_map/image）
  /obs_map/overlay 相機畫面疊地面距離線（0.5/1.0/1.5/2.0 m），用來檢查投影
  /obs_map/grid    nav_msgs/OccupancyGrid（frame obs_map：x 朝終點、y 朝左）
  /obs_map/pose    geometry_msgs/Pose2D（m、rad）

不需要 colcon build，直接跑：
  python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_node.py --ros-args --params-file <yaml>
"""
import json
import os
import math
import time
from dataclasses import fields

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Int16, String
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose2D
from tku_msgs.msg import Interface, HeadPackage, SensorPackage, Zoom


OBS_PY = os.path.expanduser('~/ros2_kid/src/strategy/strategy/obs/obs.py')


def read_obs_stay(path=OBS_PY):
    """讀 obs.py 開頭的 STAY_X / STAY_Y / STAY_THETA（比賽前當場調 stay 改的就是這裡）。讀不到回傳 None。"""
    import re
    try:
        txt = open(path, encoding='utf-8').read()
    except OSError:
        return None
    out = []
    for k in ('STAY_X', 'STAY_Y', 'STAY_THETA'):
        m = re.search(r'^' + k + r'\s*=\s*(-?[0-9.]+)', txt, re.M)
        if not m:
            return None
        out.append(float(m.group(1)))
    return tuple(out)

try:
    from .obsmap_geom import CamParams
    from .obsmap_core import MapParams, ObsMapper
except ImportError:
    from obsmap_geom import CamParams
    from obsmap_core import MapParams, ObsMapper


class ObsMapNode(Node):
    def __init__(self):
        super().__init__('obs_map')
        self.cam = CamParams()
        self.mp = MapParams()
        # dataclass 欄位全部變 ROS 參數（同名），tuple 欄位（dist）用 list
        for obj in (self.cam, self.mp):
            for f in fields(obj):
                v = getattr(obj, f.name)
                v = list(v) if isinstance(v, tuple) else v
                v = self.declare_parameter(f.name, v).value
                setattr(obj, f.name, tuple(v) if isinstance(getattr(obj, f.name), tuple) else v)
        # 步態指令換算（obs.py：STAY_X/STAY_Y 是原地踏步；單位 0.01 mm/步；period_t ms）
        # 原地踏步值預設讀 obs.py 的 STAY_X/Y/THETA（跟策略同一份）；讀不到用 12-10 版 (-400, -100, 0)
        obs_stay = read_obs_stay() or (-400.0, -100.0, 0.0)
        self.stay_x = self.declare_parameter('stay_x', obs_stay[0]).value
        self.stay_y = self.declare_parameter('stay_y', obs_stay[1]).value
        self.stay_theta = self.declare_parameter('stay_theta', obs_stay[2]).value
        # 比賽中不停下來：步態開著、指令跟 stay 差在這範圍內 = 原地踏步 → 當成掃描（多幀平均後才寫地圖）
        self.in_place_tol_xy = self.declare_parameter('in_place_tol_xy', 150.0).value
        self.in_place_tol_th = self.declare_parameter('in_place_tol_th', 1.0).value
        self.odom_kx = self.declare_parameter('odom_kx', 1.0).value   # 實測：實際前進 / 指令前進
        self.odom_ky = self.declare_parameter('odom_ky', 1.0).value
        self.period_t = self.declare_parameter('period_t_ms', 300.0).value / 1000.0
        self.head_move_ticks = self.declare_parameter('head_move_ticks', 6.0).value
        self.render_hz = self.declare_parameter('render_hz', 5.0).value
        # IMU 零點每次開機不同：reset 時（201 站好、步態關）把讀值對齊到標定當時的讀值，之後只用差值
        self.imu_rebase = self.declare_parameter('imu_rebase', True).value
        self.imu_ref_roll = self.declare_parameter('imu_ref_roll', 1.58).value
        self.imu_ref_pitch = self.declare_parameter('imu_ref_pitch', -12.6).value
        self.imu_bias = (0.0, 0.0)
        self.imu_raw = None
        # roll/pitch 低通（秒）：2026-12-21 踏步時每幀用 IMU 修正，牆距跳動 8.9 cm，用固定值只有 5.5 cm
        # （IMU 在身體、相機在頭上，走路時兩者晃法不同）→ 只跟慢變化
        self.imu_lpf_tau = self.declare_parameter('imu_lpf_tau', 0.5).value
        self.imu_lpf = None
        self.imu_lpf_t = None

        self.mapper = ObsMapper(self.cam, self.mp)
        self.bridge = CvBridge()
        self.head = {22: None, 23: None}
        self.head_goal = {22: None, 23: None}
        self.head_prev = None
        self.head_settle_until = 0.0
        self.imu = (0.0, 0.0, 0.0)
        self.cmd = (self.stay_x, self.stay_y)
        self.cmd_th = self.stay_theta
        self.gait_on = False
        self.last_img_t = None
        self.last_render = 0.0
        self.frames = 0

        qos_img = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/processed_image', self.on_image, qos_img)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(HeadPackage, '/Head_Topic', self.on_head_goal, 10)
        self.create_subscription(SensorPackage, '/package/sensorpackage', self.on_imu, 10)
        self.create_subscription(Interface, '/ChangeContinuousValue_Topic', self.on_cmd, 10)
        self.create_subscription(Int16, '/ContinousMode_Topic', self.on_gait, 10)
        self.create_subscription(Zoom, '/Zoom_In_Topic', self.on_zoom, 10)
        self.create_subscription(Bool, '/obs_map/reset', self.on_reset, 10)
        self.create_subscription(Bool, '/obs_map/end_scan', self.on_end_scan, 10)
        # 步態週期跟 walking_node 實際用的一致（2026-12-19：寫死 300 ms 但實際 280，前進少算 7%）
        self.period_from_walking = False
        self.create_subscription(String, '/walking_params', self.on_walking_params, 10)
        self.pub_wreq = self.create_publisher(Bool, '/walking_params_request', 10)
        self.wreq_timer = self.create_timer(1.0, self.request_walking_params)
        self.pub_img = self.create_publisher(Image, '/obs_map/image', 1)
        self.pub_ovl = self.create_publisher(Image, '/obs_map/overlay', 1)
        self.pub_grid = self.create_publisher(OccupancyGrid, '/obs_map/grid', 1)
        self.pub_pose = self.create_publisher(Pose2D, '/obs_map/pose', 10)
        self.create_timer(5.0, self.log_status)
        self.get_logger().info(f'obs_map 啟動：neck_z={self.cam.neck_z} fx={self.cam.fx} odom_kx={self.odom_kx} '
                               f'stay=({self.stay_x:g}, {self.stay_y:g}, {self.stay_theta:g})')

    # ---------------- callbacks ----------------
    def on_joints(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name in ('22', '23'):
                self.head[int(name)] = float(pos)

    def on_head_goal(self, msg):
        real = {1: 22, 2: 23}.get(int(msg.id))
        if real:
            self.head_goal[real] = float(msg.position)

    def on_imu(self, msg):
        self.imu_raw = (float(msg.roll), float(msg.pitch), float(msg.yaw))
        now = time.monotonic()
        rp = (self.imu_raw[0], self.imu_raw[1])
        if self.imu_lpf is None or self.imu_lpf_tau <= 0:
            self.imu_lpf = rp
        else:
            a = min(1.0, (now - self.imu_lpf_t) / self.imu_lpf_tau)
            self.imu_lpf = tuple(f + a * (x - f) for f, x in zip(self.imu_lpf, rp))
        self.imu_lpf_t = now
        self.imu = (self.imu_lpf[0] - self.imu_bias[0], self.imu_lpf[1] - self.imu_bias[1], self.imu_raw[2])

    def on_cmd(self, msg):
        self.cmd = (float(msg.x), float(msg.y))
        self.cmd_th = float(msg.theta)

    def request_walking_params(self):
        if self.period_from_walking:
            self.wreq_timer.cancel()
            return
        self.pub_wreq.publish(Bool(data=True))

    def on_walking_params(self, msg):
        try:
            pt = float(json.loads(msg.data)['period_t'])
        except (ValueError, KeyError, TypeError):
            return
        if pt > 0 and abs(pt / 1000.0 - self.period_t) > 1e-6:
            self.get_logger().info(f'period_t 依 walking_node 改成 {pt:.0f} ms（原本 {self.period_t * 1000:.0f}）')
        if pt > 0:
            self.period_t = pt / 1000.0
            self.period_from_walking = True

    def on_gait(self, msg):
        self.gait_on = int(msg.data) == 1

    def on_zoom(self, msg):
        self.cam.zoom = float(msg.zoomin)

    def on_reset(self, msg):
        if msg.data:
            self.mapper.reset()
            self.get_logger().info('地圖已清空，目前位置 = 原點')
            if self.imu_rebase and not self.gait_on and self.imu_raw is not None:
                self.imu_bias = (self.imu_lpf[0] - self.imu_ref_roll, self.imu_lpf[1] - self.imu_ref_pitch)
                self.get_logger().info(
                    f'IMU 基準：讀值 roll {self.imu_raw[0]:.2f} pitch {self.imu_raw[1]:.2f} → 對齊標定 '
                    f'({self.imu_ref_roll}, {self.imu_ref_pitch})，偏差 ({self.imu_bias[0]:+.2f}, {self.imu_bias[1]:+.2f})')

    def on_end_scan(self, msg):
        if msg.data:
            m = self.mapper.end_scan()
            self.get_logger().info(f'end_scan：比對 {"成功" if m else "沒比對/失敗"} {self.mapper.last_scan_match}')

    def head_moving(self, now):
        pan, tilt = self.head[22], self.head[23]
        moving = False
        if self.head_prev is not None and pan is not None and tilt is not None:
            if abs(pan - self.head_prev[0]) > self.head_move_ticks or abs(tilt - self.head_prev[1]) > self.head_move_ticks:
                moving = True
        for mid in (22, 23):
            g, p = self.head_goal[mid], self.head[mid]
            if g is not None and p is not None and abs(g - p) > 2 * self.head_move_ticks:
                moving = True
        self.head_prev = (pan, tilt)
        if moving:
            self.head_settle_until = now + 0.15
        return moving or now < self.head_settle_until

    def on_image(self, msg):
        now = time.monotonic()
        if self.head[22] is None or self.head[23] is None:
            return   # 還沒收到頭部角度
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        dt = 0.0 if self.last_img_t is None else min(0.5, now - self.last_img_t)
        self.last_img_t = now
        walking = self.gait_on
        if walking:
            f = dt / self.period_t
            odom = (self.odom_kx * (self.cmd[0] - self.stay_x) * 1e-5 * f,
                    self.odom_ky * (self.cmd[1] - self.stay_y) * 1e-5 * f)
        else:
            odom = (0.0, 0.0)
        moving = self.head_moving(now)
        in_place = walking and (abs(self.cmd[0] - self.stay_x) <= self.in_place_tol_xy
                                and abs(self.cmd[1] - self.stay_y) <= self.in_place_tol_xy
                                and abs(self.cmd_th - self.stay_theta) <= self.in_place_tol_th)
        self.mapper.step(img, self.head[22], self.head[23], self.imu, odom,
                         head_moving=moving, walking=walking, dt=dt, in_place=in_place)
        self.frames += 1
        L = self.mapper.loc
        self.pub_pose.publish(Pose2D(x=float(L.x), y=float(L.y), theta=float(L.yaw)))
        if now - self.last_render >= 1.0 / max(0.5, self.render_hz):
            self.last_render = now
            self.publish_views(img, msg.header)

    def publish_views(self, img, header):
        m = self.mapper.render(scale=2)
        out = self.bridge.cv2_to_imgmsg(m, 'bgr8')
        out.header = header
        self.pub_img.publish(out)
        ov = self.mapper.overlay(img, self.head[22], self.head[23], self.imu)
        out = self.bridge.cv2_to_imgmsg(ov, 'bgr8')
        out.header = header
        self.pub_ovl.publish(out)
        g = self.mapper.grid
        occ = (g.lo > 1.0).any(axis=0)
        free = (g.lo < -0.5).all(axis=0)
        data = np.full((g.nx, g.ny), -1, np.int8)
        data[free] = 0
        data[occ] = 100
        gm = OccupancyGrid()
        gm.header.stamp = header.stamp
        gm.header.frame_id = 'obs_map'
        gm.info.resolution = float(self.mp.res)
        gm.info.width = g.nx       # OccupancyGrid 是 row-major：row = y、col = x
        gm.info.height = g.ny
        gm.info.origin.position.x = float(self.mp.x_min)
        gm.info.origin.position.y = float(self.mp.y_min)
        gm.data = data.T.ravel().tolist()
        self.pub_grid.publish(gm)

    def log_status(self):
        L = self.mapper.loc
        self.get_logger().info(
            f'frames={self.frames} pose=({L.x:.2f},{L.y:.2f},{math.degrees(L.yaw):.1f}°) sigma={L.sigma*100:.0f}cm '
            f'gait={"on" if self.gait_on else "off"} scan_buf={len(self.mapper.scan_buf)} '
            f'anchor_cells={self.mapper.grid.n_anchor()} head=({self.head[22]},{self.head[23]}) imu={tuple(round(v, 1) for v in self.imu)}')


def main(args=None):
    rclpy.init(args=args)
    node = ObsMapNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
