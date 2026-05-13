#!/usr/bin/env python3
import sys
import os
import math
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from wyx.go_to_goal import GoToGoal, normalize_angle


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
    pos_file = os.path.join(os.path.dirname(__file__), 'pos5.txt')
    waypoints = load_waypoints(pos_file)

    print(f"共加载 {len(waypoints)} 个路径点:")
    for i, (x, y) in enumerate(waypoints):
        print(f"  [{i+1}] ({x:.4f}, {y:.4f})")

    nav = GoToGoal(max_speed=1.0, gait_id=10, distance_tol=0.05)

    try:
        nav.start()

        # 第一个航点：GoToGoal 闭环导航
        print(f"\n>>> 航点 [1] ({waypoints[0][0]:.2f}, {waypoints[0][1]:.2f}) GoToGoal")
        nav.max_speed = 0.6
        nav.go_to(*waypoints[0])

        # 中间航点 (1 到 -2)：open-loop move_free 模式
        for i, (wx, wy) in enumerate(waypoints[1:-1], start=2):
            print(f"\n>>> 航点 [{i}] ({wx:.2f}, {wy:.2f}) move_free 模式")

            x, y, yaw = nav._read_state()
            dx = wx - x
            dy = wy - y
            distance = math.sqrt(dx * dx + dy * dy)
            target_angle = math.atan2(dy, dx)
            heading_error = normalize_angle(target_angle - yaw)

            print(f"  ({x:+.2f},{y:+.2f}) yaw={math.degrees(yaw):+.1f}° "
                  f"tgt={math.degrees(target_angle):+.1f}° "
                  f"err={math.degrees(heading_error):+.1f}° "
                  f"dist={distance:.2f}m")

            # 原地转向
            turn_dir = 1 if heading_error > 0 else -1
            turn_time = abs(heading_error) / 0.8
            print(f"  转向... (wz={0.8 * turn_dir:+.1f}, {turn_time:.1f}s)")
            nav.motion.move(nav.gait_id, wz=0.8 * turn_dir)
            time.sleep(turn_time)

            # 直线前进 (vy=0.1 抵消右倾下滑)
            move_time = distance / 0.6
            print(f"  前进... (vx=0.6, vy=0.1, {move_time:.1f}s)")
            nav.motion.move(nav.gait_id, vx=0.6, vy=0.1)
            time.sleep(move_time)

        # 最后一个航点：GoToGoal 闭环导航
        print(f"\n>>> 航点 [{len(waypoints)}] ({waypoints[-1][0]:.2f}, {waypoints[-1][1]:.2f}) GoToGoal")
        nav.max_speed = 0.3
        nav.go_to(*waypoints[-1])

    except KeyboardInterrupt:
        print("\n中断")
    finally:
        nav.stop()
        print("导航完成")