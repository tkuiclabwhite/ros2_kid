#!/usr/bin/env python3
# coding=utf-8
"""上機量步態用：用固定步長走固定秒數，前後原地踏步，印出 IMU yaw 變化。

不需要 build，直接跑（機器人上，先 source humble 和 ros2_kid）：
  python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 2500 --y 200 --sec 10

流程：檢查 walking_node 目前的步態參數 = ini（不一樣就不走）→ 送原地踏步值 → 開步態 → 踏 --pre 秒 → 送 (x, y, theta) 走 --sec 秒 → 送原地踏步 --post 秒 → 關步態。
x 比 --ramp_start 大時照 obs.py 的 max_speed 加速：從 --ramp_start 開始，每 --ramp_dt 秒加 --ramp_step，加到 x。
（2026-12-18 實機：直接從原地踏步跳到 2500 會走得跌跌撞撞。）
Ctrl-C 任何時候都會先送原地踏步、再關步態。
步態參數：讀 --gait_ini（預設 obs/Parameter/WalkingParameter.ini，網頁 Load/Save 的那個檔），
照網頁 SendGaitParam 組成 JSON 發到 /walking_params_update：com_y_swing、period_t、Tdsp(=t_dsp)、
lift_height、COM_HEIGHT=29.5、COM_Y_shift=0（不送 width_size/STAND_HEIGHT，不會動到站姿）。
不送的話 walking_node 會用 Parameter.py 的預設值走（period_t 360、lift 2.5；2026-12-18 B-7 踏不起來的原因）。
--only_gait：只送步態參數就結束，不走。注意 JSON 帶 COM_HEIGHT，walking_node 收到會重算站姿（網頁也一樣），
  所以要在 sector 29 → 201 之前送。走的時候不重送，只用 /walking_params_request 問目前值來比對。
步長數值跟 obs.py 一樣（Walking 的 ContinuousValue 單位），預設原地踏步 = 讀 obs.py 的 STAY_X/Y/THETA。
"""
import argparse
import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int16, String
from tku_msgs.msg import Interface, SensorPackage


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


class GaitTest(Node):
    def __init__(self):
        super().__init__('obsmap_gait_test')
        self.mode_pub = self.create_publisher(Int16, '/ContinousMode_Topic', 10)
        self.val_pub = self.create_publisher(Interface, '/ChangeContinuousValue_Topic', 10)
        self.rpy = None
        self.create_subscription(SensorPackage, '/package/sensorpackage', self._imu, 10)
        self.param_pub = self.create_publisher(String, '/walking_params_update', 10)
        self.echo = None
        self.create_subscription(String, '/walking_params', self._echo, 10)

    def _echo(self, m):
        try:
            self.echo = json.loads(m.data)
        except ValueError:
            pass

    def send_gait(self, params):
        """發步態參數，等 walking_node 回傳 /walking_params 確認。回傳 True = 對上了。"""
        t_end = time.time() + 3.0
        while self.param_pub.get_subscription_count() == 0 and time.time() < t_end:
            self.wait(0.1)
        if self.param_pub.get_subscription_count() == 0:
            print('!! /walking_params_update 沒有人訂閱（walking_node 沒開？）')
            return False
        self.echo = None
        self.param_pub.publish(String(data=json.dumps(params)))
        t_end = time.time() + 2.0
        while self.echo is None and time.time() < t_end:
            self.wait(0.05)
        if self.echo is None:
            print('!! 送了，但 2 秒內沒收到 /walking_params 回傳，不確定有沒有套用')
            return False
        return self._compare(params, '送出')

    def check_gait(self, params):
        """不改參數，只問 walking_node 目前值，跟 ini 比對。"""
        req = self.create_publisher(Bool, '/walking_params_request', 10)
        t_end = time.time() + 3.0
        while req.get_subscription_count() == 0 and time.time() < t_end:
            self.wait(0.1)
        self.echo = None
        req.publish(Bool(data=True))
        t_end = time.time() + 2.0
        while self.echo is None and time.time() < t_end:
            self.wait(0.05)
        if self.echo is None:
            print('!! 問不到 walking_node 目前的步態參數（walking_node 沒開？）')
            return False
        return self._compare(params, 'ini')

    def _compare(self, params, tag):
        bad = {k: (v, self.echo.get(k)) for k, v in params.items()
               if self.echo.get(k) is None or abs(float(self.echo[k]) - float(v)) > 1e-6}
        if bad:
            print(f'!! walking_node 目前的值跟{tag}不一樣（{tag}, walking_node）：{bad}')
            return False
        print(f'步態參數一致：{params}')
        return True

    def _imu(self, m):
        self.rpy = (m.roll, m.pitch, m.yaw)

    def value(self, x, y, th):
        m = Interface()
        m.x, m.y, m.theta = float(x), float(y), float(th)
        m.walking_mode = 0
        self.val_pub.publish(m)

    def mode(self, on):
        m = Int16()
        m.data = 1 if on else 0
        self.mode_pub.publish(m)

    def wait(self, sec):
        t_end = time.time() + sec
        while time.time() < t_end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)


def read_gait_ini(path):
    """讀網頁存的 WalkingParameter.ini（key=value），照網頁 SendGaitParam 組步態參數。"""
    raw = {}
    with open(path, encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if not line or line[0] in '#;[' or '=' not in line:
                continue
            k, v = line.split('=', 1)
            raw[k.strip()] = v.strip()
    need = ('com_y_swing', 'period_t', 't_dsp', 'lift_height')
    miss = [k for k in need if k not in raw]
    if miss:
        raise SystemExit(f'!! {path} 少了 {miss}，停止（不用預設值走）')
    return {
        'com_y_swing': float(raw['com_y_swing']),
        'period_t': float(raw['period_t']),
        'Tdsp': float(raw['t_dsp']),
        'lift_height': float(raw['lift_height']),
        'COM_HEIGHT': 29.5,
        'COM_Y_shift': 0.0,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gait_ini', default=os.path.expanduser(
        '~/ros2_kid/src/strategy/strategy/obs/Parameter/WalkingParameter.ini'))
    ap.add_argument('--only_gait', action='store_true', help='只送步態參數，不走')
    ap.add_argument('--x', type=float, default=None)
    ap.add_argument('--y', type=float, default=0, help='機器人上 obs.py 前進 y=0（舊版 200）')
    ap.add_argument('--theta', type=float, default=0, help='機器人上 obs.py 前進 theta=0（舊版 -0.5）')
    ap.add_argument('--sec', type=float, default=None, help='用 (x, y, theta) 走幾秒')
    ap.add_argument('--pre', type=float, default=3.0, help='開走前原地踏步幾秒')
    ap.add_argument('--post', type=float, default=2.0, help='走完原地踏步幾秒再關步態')
    ap.add_argument('--ramp_start', type=float, default=1500, help='obs.py total_movement 起始值')
    ap.add_argument('--ramp_step', type=float, default=200)
    ap.add_argument('--ramp_dt', type=float, default=0.3, help='每幾秒加一次（obs.py 是每圈加一次，約一個步態週期）')
    # 原地踏步值預設讀 obs.py 的 STAY_X/Y/THETA（當場調 stay 改那裡就好）；讀不到用 12-10 版 (-400, -100, 0)
    ap.add_argument('--stay_x', type=float, default=None)
    ap.add_argument('--stay_y', type=float, default=None)
    ap.add_argument('--stay_theta', type=float, default=None)
    ap.add_argument('--stay_only', action='store_true', help='走的值 = 原地踏步值（量 stay 會不會轉、會不會漂）')
    a = ap.parse_args()
    obs_stay = read_obs_stay()
    base = obs_stay if obs_stay else (-400.0, -100.0, 0.0)
    a.stay_x = base[0] if a.stay_x is None else a.stay_x
    a.stay_y = base[1] if a.stay_y is None else a.stay_y
    a.stay_theta = base[2] if a.stay_theta is None else a.stay_theta
    print(f'原地踏步值 ({a.stay_x:g}, {a.stay_y:g}, {a.stay_theta:g})  來源：{OBS_PY if obs_stay else "預設（讀不到 obs.py）"}')
    if a.stay_only:
        a.x, a.y, a.theta = a.stay_x, a.stay_y, a.stay_theta
    if not a.only_gait and (a.x is None or a.sec is None):
        ap.error('要走的話 --x 和 --sec 都要給（只送參數用 --only_gait）')
    gait = read_gait_ini(a.gait_ini)
    print(f'步態參數檔：{a.gait_ini}')

    rclpy.init()
    n = GaitTest()
    ok = n.send_gait(gait) if a.only_gait else n.check_gait(gait)
    if a.only_gait or not ok:
        if not ok:
            print('!! 步態參數不對，不走。先跑一次 B-1（會送參數再做站姿）。')
        n.destroy_node()
        rclpy.try_shutdown()
        sys.exit(0 if ok else 1)
    stay = (a.stay_x, a.stay_y, a.stay_theta)
    try:
        # /ContinousMode_Topic、/ChangeContinuousValue_Topic 都有 walking 和 obsmap_node 兩個訂閱者，等兩個都連上
        t_end = time.time() + 5.0
        while min(n.mode_pub.get_subscription_count(), n.val_pub.get_subscription_count()) < 2 and time.time() < t_end:
            n.wait(0.1)
        print(f'訂閱者：ContinousMode {n.mode_pub.get_subscription_count()} 個、ContinuousValue {n.val_pub.get_subscription_count()} 個')
        n.wait(0.5)   # 收一筆 IMU
        if n.rpy is None:
            print('!! 沒收到 /package/sensorpackage（IMU）。yaw 不會印，但照樣會走。')
        yaw0 = n.rpy[2] if n.rpy else None
        print(f'開始  IMU rpy = {n.rpy}')
        print(f'原地踏步 {stay}，{a.pre:.1f} 秒')
        n.value(*stay)
        n.wait(0.2)
        n.mode(True)
        n.wait(a.pre)
        yaw1 = n.rpy[2] if n.rpy else None
        print(f'走  ({a.x}, {a.y}, {a.theta})，{a.sec:.1f} 秒')
        t0 = time.time()
        if a.x > a.ramp_start:
            xr = a.ramp_start
            while xr < a.x and time.time() - t0 < a.sec:
                n.value(xr, a.y, a.theta)
                print(f'  x = {xr:.0f}', flush=True)
                n.wait(a.ramp_dt)
                xr += a.ramp_step
        n.value(a.x, a.y, a.theta)
        n.wait(max(0.0, a.sec - (time.time() - t0)))
        t1 = time.time()
        n.value(*stay)
        yaw2 = n.rpy[2] if n.rpy else None
        n.wait(a.post)
    except KeyboardInterrupt:
        print('\nCtrl-C：停')
        yaw1 = yaw2 = None
        t0 = t1 = 0.0
    finally:
        n.value(*stay)
        n.wait(0.3)
        n.mode(False)
        n.wait(0.5)
    yaw3 = n.rpy[2] if n.rpy else None
    print(f'結束  IMU rpy = {n.rpy}')
    if None not in (yaw0, yaw1, yaw2, yaw3):
        print(f'RESULT x={a.x} y={a.y} theta={a.theta} sec={t1 - t0:.2f}  '
              f'yaw: 踏步前 {yaw0:.1f} 開走 {yaw1:.1f} 走完 {yaw2:.1f} 停 {yaw3:.1f}  '
              f'走的那段 Δyaw = {yaw2 - yaw1:+.1f}°')
    print('→ 現在用捲尺量：腳跟中點從起點到終點的前後 / 左右距離（cm），寫進 REAL_TEST 表格')
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
