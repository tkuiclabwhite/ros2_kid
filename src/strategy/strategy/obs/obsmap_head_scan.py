#!/usr/bin/env python3
# coding=utf-8
"""上機標定用：頭部照固定網格轉一輪，每個位置停 --hold 秒（給 bag 錄靜止畫面）。

負的 pan 要寫成 --pans=-30,0,30（有等號），不然 argparse 會把 -30 當成選項。
不需要 build，直接跑（機器人上，先 source humble 和 ros2_kid）：
  python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_head_scan.py

pan：2048 ± 角度（0.088°/格）；tilt：直接給刻度。預設 = 模擬裡的掃描網格加一排更低的。
每到一個位置印 "POSE i pan tilt"，結束回到 pan 2048、tilt = 最後一排。
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from tku_msgs.msg import HeadPackage


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pans', default='-60,-30,0,30,60', help='水平角度（度），逗號分隔')
    ap.add_argument('--tilts', default='1650,1550,1450', help='垂直刻度，逗號分隔')
    ap.add_argument('--hold', type=float, default=2.0, help='每個位置停幾秒')
    ap.add_argument('--speed', type=int, default=80, help='頭部馬達速度（不要給 0 = 全速）')
    a = ap.parse_args()
    pans = [float(v) for v in a.pans.split(',')]
    tilts = [int(v) for v in a.tilts.split(',')]
    speed = max(1, a.speed)

    rclpy.init()
    n = Node('obsmap_head_scan')
    pub = n.create_publisher(HeadPackage, '/Head_Topic', 10)

    def head(mid, pos):
        m = HeadPackage()
        m.id, m.position, m.speed = mid, int(pos), speed
        pub.publish(m)

    def wait(sec):
        t_end = time.time() + sec
        while time.time() < t_end and rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.05)

    # /Head_Topic 有 driver 和 obsmap_node 兩個訂閱者；只等到一個就送，driver 可能收不到（2026-12-21 頭不動）
    t_end = time.time() + 5.0
    while pub.get_subscription_count() < 2 and time.time() < t_end:
        wait(0.1)
    print(f'/Head_Topic 訂閱者 {pub.get_subscription_count()} 個（driver + 地圖節點 = 2）', flush=True)
    if pub.get_subscription_count() == 0:
        print('!! 沒有人訂閱 /Head_Topic（馬達 driver 沒開？），停止')
        n.destroy_node()
        rclpy.try_shutdown()
        return
    wait(0.5)
    k = 0
    try:
        for i, t in enumerate(tilts):
            row = pans if i % 2 == 0 else pans[::-1]
            for p in row:
                pt = int(round(2048 + p / 0.088))
                head(1, pt)
                head(2, t)
                wait(1.2)          # 轉過去
                print(f'POSE {k} pan={pt} ({p:+.0f}°) tilt={t}  t={time.time():.2f}', flush=True)
                wait(a.hold)
                k += 1
    except KeyboardInterrupt:
        print('\nCtrl-C')
    finally:
        head(1, 2048)
        head(2, tilts[-1])
        wait(0.5)
    print('掃描結束')
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
