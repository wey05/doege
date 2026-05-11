#!/usr/bin/env python3
"""
nav_path4.py - pos4.txt 路径导航, 全程 1m/s, 点2→3段使用低姿匍匐

直接调用 test_low_stance_expand.py 的 Robot_Ctrl + send_expanded_gait

用法:
    python3 wyx/nav_path4.py
"""
import sys
import os
import time
import math

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from wyx.go_to_goal import GoToGoal
from test.test_low_stance_expand import Robot_Ctrl, send_expanded_gait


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


def compute_distance(p1, p2):
    return math.sqrt((p2[0] - p1[0]) ** 2 + (p2[1] - p1[1]) ** 2)


def main():
    pos_file = os.path.join(os.path.dirname(__file__), 'pos4.txt')
    waypoints = load_waypoints(pos_file)

    print(f"共加载 {len(waypoints)} 个路径点:")
    for i, (x, y) in enumerate(waypoints):
        print(f"  [{i+1}] ({x:.4f}, {y:.4f})")
    for i in range(len(waypoints) - 1):
        d = compute_distance(waypoints[i], waypoints[i + 1])
        print(f"  点{i+1}→点{i+2}: {d:.2f}m")

    p1, p2, p3 = waypoints

    # ============================================================
    # 段 1: GoToGoal 导航点 1 → 点 2
    # ============================================================
    nav = GoToGoal(max_speed=1.0, gait_id=10)
    try:
        nav.start()

        print(f"\n>>> [1/3] 导航至点 1 ({p1[0]:.4f}, {p1[1]:.4f}) ...")
        nav.max_speed = 1.0
        nav.go_to(*p1)

        print(f"\n>>> [2/3] 导航至点 2 ({p2[0]:.4f}, {p2[1]:.4f}) ...")
        nav.go_to(*p2)

        # ---- 保存位置+朝向, 然后完全停止 GoToGoal ----
        x, y = nav.tracker.get_position_xy()
        yaw = nav.tracker.get_yaw()
        nav.motion.stop()
        time.sleep(0.5)
        nav.motion.quit()
        nav.tracker.stop()

    except KeyboardInterrupt:
        nav.motion.quit()
        nav.tracker.stop()
        print("\n中断")
        return

    # ============================================================
    # 段 2: 低姿匍匐 点 2 → 点 3
    # ============================================================
    print(f"\n>>> [3/3] 低姿匍匐至点 3 ({p3[0]:.4f}, {p3[1]:.4f}) ...")

    ctrl = Robot_Ctrl()
    ctrl.run()
    msg = ctrl.cmd_msg

    try:
        # 1) 先站立 (robot 刚完成 GoToGoal 运动, 确认站稳)
        msg.mode = 12
        msg.gait_id = 0
        msg.life_count += 1
        ctrl.Send_cmd(msg)
        ctrl.Wait_finish(12, 0)
        time.sleep(1.0)

        # 2) 原地转向对准点 3
        target_angle = math.atan2(p3[1] - y, p3[0] - x)
        heading_err = target_angle - yaw
        while heading_err > math.pi:
            heading_err -= 2 * math.pi
        while heading_err < -math.pi:
            heading_err += 2 * math.pi

        if abs(heading_err) > 0.1:
            print(f"  转向对准目标 (error={math.degrees(heading_err):.1f}°) ...")
            turn_wz = 0.5 if heading_err > 0 else -0.5
            msg.mode = 11
            msg.gait_id = 10
            msg.vel_des = [0.0, 0.0, turn_wz]
            msg.rpy_des = [0.0, 0.0, 0.0]
            msg.pos_des = [0.0, 0.0, 0.25]
            turn_count = max(1, int(abs(heading_err) / 0.5 / 0.05))
            for _ in range(turn_count):
                msg.life_count += 1
                ctrl.Send_cmd(msg)
                time.sleep(0.05)
            msg.mode = 12
            msg.gait_id = 0
            msg.duration = 0
            msg.vel_des = [0.0, 0.0, 0.0]
            msg.life_count += 1
            ctrl.Send_cmd(msg)
            ctrl.Wait_finish(12, 0)
            time.sleep(0.5)

        # 3) 低姿匍匐
        dist_23 = compute_distance(p2, p3)
        duration_s = dist_23 / 1.0 + 0.5
        print(f"  距离: {dist_23:.2f}m, 步态持续: {duration_s:.1f}s")

        send_expanded_gait(ctrl, duration_s, speed=1.0)

    except KeyboardInterrupt:
        print("\n中断, 安全趴下...")
        msg.mode = 7
        msg.gait_id = 0
        msg.life_count += 1
        ctrl.Send_cmd(msg)

    ctrl.quit()

    # ============================================================
    # 段 3: 重建 GoToGoal, 微调到点 3
    # ============================================================
    nav2 = GoToGoal(max_speed=1.0, gait_id=10)
    try:
        nav2.start()

        x, y = nav2.tracker.get_position_xy()
        final_dist = math.sqrt((p3[0] - x) ** 2 + (p3[1] - y) ** 2)
        print(f"  低姿完成后距点3: {final_dist:.3f}m")
        if final_dist > nav2.distance_tol:
            print("  微调中...")
            nav2.go_to(*p3)

        print(f"\n>>> 导航完成")

    except KeyboardInterrupt:
        print("\n中断")

    nav2.stop()
    print("退出")


if __name__ == '__main__':
    main()