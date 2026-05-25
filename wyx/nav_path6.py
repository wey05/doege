#!/usr/bin/env python3
"""
nav_path6.py - 导航至pos6第一个点 -> 转向-90° -> 跳跃 -> 导航剩余点位

用法:
    python3 wyx/nav_path6.py
"""
import sys
import os
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from wyx.go_to_goal import GoToGoal
from wyx.turn_angle import turn_to, cleanup as turn_cleanup
from motion_list import MotionLib


def load_waypoints(filepath):
    waypoints = []
    with open(filepath, 'r') as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split()
            waypoints.append((float(parts[0]), float(parts[1])))
    return waypoints


if __name__ == '__main__':
    pos_file = os.path.join(os.path.dirname(__file__), 'pos6.txt')
    waypoints = load_waypoints(pos_file)

    print(f"共加载 {len(waypoints)} 个路径点:")
    for i, (x, y) in enumerate(waypoints):
        print(f"  [{i+1}] ({x:.4f}, {y:.4f})")

    # ============================================================
    # 段 1: GoToGoal 导航至第一个路径点
    # ============================================================
    nav = GoToGoal(max_speed=1.6, gait_id=10)
    try:
        nav.start()
        print(f"\n>>> 导航至第一个路径点 ({waypoints[0][0]:.4f}, {waypoints[0][1]:.4f}) ...")
        nav.go_to(*waypoints[0])
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        nav.motion.stop()
        nav.motion.quit()
        nav.tracker.stop()

    # ============================================================
    # 段 2: 转向至 -90°
    # ============================================================
    print("\n>>> 原地转向至 yaw=180° ...")
    try:
        turn_to(180)
    finally:
        turn_cleanup(lie_down=False)

    print("\n>>> 前进10cm ...")
    m = MotionLib()
    m.stand_up()
    time.sleep(0.5)
    t0 = time.time()
    while time.time() - t0 < 0.2:
        m.move(10, vx=0.5, vy=0.0, wz=0.0)
        time.sleep(0.05)
    m.stop()
    m.quit()

    # ============================================================
    # 段 3: 跳跃 (内部已含 stand_up)
    # ============================================================
    print("\n>>> 执行前跳 ...")
    motion = MotionLib()
    try:
        motion.jump_forward()
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        motion.quit()

    # ============================================================
    # 段 4: 导航 pos6 剩余路径点
    # ============================================================
    nav2 = GoToGoal(max_speed=1, gait_id=10)
    try:
        nav2.start()
        print("\n>>> 导航剩余路径点 ...")
        nav2.go_to_path(waypoints[1:])
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        nav2.motion.stop()
        nav2.motion.quit()
        nav2.tracker.stop()
        print("导航完成")

    print("\n>>> 原地转向至 yaw=0 ...")
    try:
        turn_to(0)
    finally:
        turn_cleanup(lie_down=False)

