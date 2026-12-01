#!/usr/bin/env python3
# coding=utf-8
"""斯巴達（Spartan Race）策略入口：依子指令分派到各關卡。

    ros2 run strategy sr        # 不加子指令 = 上下板（lc）
    ros2 run strategy sr lc     # 上下板
    ros2 run strategy sr bm     # 平衡木

兩個關卡共用 sr/Parameter（顏色模型、步態參數等）。
寫法比照大人型 strategy/pk/pk.py。
"""
import sys

MODES = ('lc', 'bm')
DEFAULT_MODE = 'lc'


def main():
    # 子指令要在 rclpy 解析 argv 之前拿掉；第一個參數不是子指令（例如 --ros-args）就用預設
    if len(sys.argv) >= 2 and sys.argv[1] in MODES:
        mode = sys.argv.pop(1)
    elif len(sys.argv) >= 2 and not sys.argv[1].startswith('-'):
        print(f'Usage: ros2 run strategy sr [{"|".join(MODES)}]（不加預設 {DEFAULT_MODE}）')
        sys.exit(1)
    else:
        mode = DEFAULT_MODE

    if mode == 'lc':
        from strategy.sr.lc import main as mode_main
    else:
        from strategy.sr.bm import main as mode_main
    mode_main()


if __name__ == '__main__':
    main()
