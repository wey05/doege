#!/usr/bin/env python3
"""
test_nav_move_free.py — 验证 nav_path5 的 move_free 模式
复用 GoToGoal 的 tracker 定位 + motion.move() 发送 vx=0.6, vy=0.3

流程: 站立 → 读位置 → 转向某目标 → 前进 5秒 (vx=0.6, vy=0.3) → 停 → 趴下
"""
import sys
import os
import math
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from wyx.go_to_goal import GoToGoal, normalize_angle

if __name__ == '__main__':
    nav = GoToGoal(max_speed=1.0, gait_id=10, distance_tol=0.05)

    try:
        nav.start()

        x, y, yaw = nav._read_state()
        print(f"初始位置: ({x:+.2f}, {y:+.2f}), yaw={math.degrees(yaw):+.1f}°")

        # 转向目标：前方 3m 偏左 0.5m 的方向
        target_x = x + 3.0
        target_y = y + 0.5
        dx = target_x - x
        dy = target_y - y
        target_angle = math.atan2(dy, dx)
        heading_error = normalize_angle(target_angle - yaw)

        print(f"目标方向: {math.degrees(target_angle):+.1f}°, "
              f"偏差: {math.degrees(heading_error):+.1f}°")

        # 原地转向
        if abs(heading_error) > 0.02:
            turn_dir = 1 if heading_error > 0 else -1
            turn_time = abs(heading_error) / 0.8
            print(f"转向... (wz={0.8 * turn_dir:+.1f}, {turn_time:.1f}s)")
            nav.motion.move(nav.gait_id, wz=0.8 * turn_dir)
            time.sleep(turn_time)

        # 前进 5 秒 (vx=0.6, vy=0.3 抵消右倾)
        print("前进... (vx=0.6, vy=0.3, 5s)")
        nav.motion.move(nav.gait_id, vx=0.6, vy=0.3)
        time.sleep(5.0)

        # 停
        print("停止...")
        nav.motion.stop()
        time.sleep(1.0)

        # 读终点位置
        x2, y2, yaw2 = nav._read_state()
        print(f"终点位置: ({x2:+.2f}, {y2:+.2f}), "
              f"位移: ({x2 - x:+.2f}, {y2 - y:+.2f})")

    except KeyboardInterrupt:
        print("\n中断")
    finally:
        nav.stop()
        print("测试完成")
