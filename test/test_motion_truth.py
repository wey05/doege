#!/usr/bin/env python3
"""
test_motion_truth.py - 测试 MotionTruth 全部功能
依次执行: 前进、后退、左横移、右横移、左转、右转、转到朝向、导航到坐标、路径点序列
"""
import sys
import os
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from motion_truth import MotionTruth


def main():
    mt = MotionTruth(speed=0.6)

    try:
        mt.start()

        print("=" * 60)
        print("  MotionTruth 功能测试")
        print("=" * 60)

        # 1. 初始状态
        print("\n[1/10] 初始状态")
        mt.print_state()

        # 2. 前进
        print("\n[2/10] 前进 1.5m")
        mt.forward(1.5)
        mt.print_state()

        # 3. 后退
        print("\n[3/10] 后退 0.5m")
        mt.backward(0.5)
        mt.print_state()

        # 4. 左横移
        print("\n[4/10] 左横移 0.5m")
        mt.strafe_left(0.5)
        mt.print_state()

        # 5. 右横移
        print("\n[5/10] 右横移 0.5m")
        mt.strafe_right(0.5)
        mt.print_state()

        # 6. 左转
        print("\n[6/10] 左转 90°")
        mt.turn_left(90)
        mt.print_state()

        # 7. 右转
        print("\n[7/10] 右转 45°")
        mt.turn_right(45)
        mt.print_state()

        # 8. 转到绝对朝向
        print("\n[8/10] 转到朝向 0°")
        mt.turn_to(0)
        mt.print_state()

        # 9. 导航到坐标 (开启调试打印)
        print("\n[9/10] 导航到 (2.0, 1.0) [开启调试]")
        mt.set_debug(True)
        mt.go_to(2.0, 1.0)
        mt.set_debug(False)
        mt.print_state()

        # 10. 路径点序列
        print("\n[10/10] 路径点序列: (2,2) -> (0,2) -> (0,0)")
        mt.go_to_path([
            (2.0, 2.0),
            (0.0, 2.0),
            (0.0, 0.0),
        ])
        mt.print_state()

        print("\n" + "=" * 60)
        print("  测试完成!")
        print("=" * 60)

    except KeyboardInterrupt:
        print("\n中断")

    mt.stop()


if __name__ == '__main__':
    main()