#!/usr/bin/env python3
"""
test_trot_fast_lib.py — 基于 MotionLib 的向前快步小跑测试
使用 gait_id=10 (TROT_FAST)，速度 1.0m/s，跑动距离 3m
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from motion_list import MotionLib


def main():
    motion = MotionLib()

    try:
        motion.stand_up()

        distance = 3.0  # 前进距离 m
        speed = 0.6     # 前进速度 m/s

        print(f">>> 快步小跑前进 {distance}m, 速度 {speed}m/s")
        motion.walk_forward(distance, speed, gait_id=10)

        motion.lie_down()
        print(">>> 测试完成")

    except KeyboardInterrupt:
        print("\n中断，安全趴下")
        motion.lie_down()

    motion.quit()


if __name__ == '__main__':
    main()
