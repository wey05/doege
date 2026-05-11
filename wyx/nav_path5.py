#!/usr/bin/env python3
import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from wyx.go_to_goal import GoToGoal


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
        nav.max_speed = 0.6
        nav.go_to(*waypoints[0])
        nav.max_speed = 0.45
        nav.go_to_path(waypoints[1:])
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        nav.stop()
        print("导航完成")