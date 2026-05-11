#!/usr/bin/env python3
"""
nav_path4.py - 导航至第一个路径点, 然后分别在 yaw=90° 和 yaw=-90° 方向
执行 test_change 变换步态综合测试 (小跑 → 低姿匍匐 → 小跑)

用法:
    python3 wyx/nav_path4.py
"""
import sys
import os
import time
import math

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from wyx.go_to_goal import GoToGoal
from wyx.turn_angle import turn_to, cleanup as turn_cleanup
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


def _wrap_life(lc):
    """life_count 封装到 signed byte 范围 [-128, 127]"""
    lc = (lc + 1) % 256
    if lc > 127:
        lc -= 256
    return lc


def _send(ctrl, msg):
    """发送命令, 自动封装 life_count"""
    msg.life_count = _wrap_life(msg.life_count)
    ctrl.Send_cmd(msg)


def main():
    pos_file = os.path.join(os.path.dirname(__file__), 'pos4.txt')
    waypoints = load_waypoints(pos_file)

    p1 = waypoints[0]

    print(f"共加载 {len(waypoints)} 个路径点, 仅使用第一个: ({p1[0]:.4f}, {p1[1]:.4f})")

    # ============================================================
    # 段 1: GoToGoal 导航至第一个路径点
    # ============================================================
    nav = GoToGoal(max_speed=1.0, gait_id=10)
    try:
        nav.start()
        print(f"\n>>> 导航至第一个路径点 ({p1[0]:.4f}, {p1[1]:.4f}) ...")
        nav.go_to(*p1)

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
    # test_change 参数
    # ============================================================
    TROT_SPEED = 1.0
    TROT1_DURATION = 2.35
    TROT2_DURATION = 1.8
    TROT1_DURATION_BACk = 1.65
    TROT2_DURATION_BACK = 2.65
    TROT3_DURATION = 0
    TROT4_DURATION = 1 
    CRAWL2_DURATION = 4
    CRAWL_DURATION = 3

    def do_change_sequence(ctrl, msg, label):
        print(f"\n{'='*60}")
        print(f"  [{label}] 小跑 {TROT1_DURATION}s ({TROT_SPEED} m/s) → 低姿匍匐 {CRAWL_DURATION}s → 小跑 {TROT2_DURATION}s")
        print(f"{'='*60}")

        # 1) 站立
        print(">>> 站立...")
        msg.mode = 12
        msg.gait_id = 0
        msg.contact = 0
        _send(ctrl, msg)
        ctrl.Wait_finish(12, 0)


        # 2) 第一段小跑
        print(f">>> 第一段小跑前进, 速度 {TROT_SPEED}m/s, 持续 {TROT1_DURATION}s...")
        msg.mode = 11
        msg.gait_id = 10
        msg.vel_des = [TROT_SPEED, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        _send(ctrl, msg)
        time.sleep(TROT1_DURATION)

        # 3) 停止小跑, 恢复站立
        print(">>> 停止小跑, 恢复站立...")
        msg.mode = 12
        msg.gait_id = 0
        msg.contact = 0
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        _send(ctrl, msg)
        ctrl.Wait_finish(12, 0)
   

        # 4) 低姿匍匐
        print(f">>> 低姿匍匐 {CRAWL_DURATION} 秒...")
        send_expanded_gait(ctrl, CRAWL_DURATION)
        print(">>> 低姿匍匐完成, 已恢复站立")

        # 5) 站立巩固
        print(">>> 站立巩固...")
        msg.mode = 12
        msg.gait_id = 0
        msg.contact = 0
        msg.duration = 0
        _send(ctrl, msg)
      

        # 6) 第二段小跑
        print(f">>> 第二段小跑前进, 速度 {TROT_SPEED}m/s, 持续 {TROT2_DURATION}s...")
        msg.mode = 11
        msg.gait_id = 10
        msg.vel_des = [TROT_SPEED, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        _send(ctrl, msg)
        time.sleep(TROT2_DURATION)

        print(">>> 停止小跑...")
        msg.vel_des = [0.0, 0.0, 0.0]
        _send(ctrl, msg)
        



    def do_change_sequence_back(ctrl, msg, label):
        print(f"\n{'='*60}")
        print(f"  [{label}] 小跑 {TROT1_DURATION_BACk}s ({TROT_SPEED} m/s) → 低姿匍匐 {CRAWL_DURATION}s → 小跑 {TROT2_DURATION_BACK}s")
        print(f"{'='*60}")

        # 1) 站立
        print(">>> 站立...")
        msg.mode = 12
        msg.gait_id = 0
        msg.contact = 0
        _send(ctrl, msg)
        ctrl.Wait_finish(12, 0)


        # 2) 第一段小跑
        print(f">>> 第一段小跑前进, 速度 {TROT_SPEED}m/s, 持续 {TROT1_DURATION_BACk}s...")
        msg.mode = 11
        msg.gait_id = 10
        msg.vel_des = [TROT_SPEED, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        _send(ctrl, msg)
        time.sleep(TROT1_DURATION_BACk)

        # 3) 停止小跑, 恢复站立
        print(">>> 停止小跑, 恢复站立...")
        msg.mode = 12
        msg.gait_id = 0
        msg.contact = 0
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        _send(ctrl, msg)
        ctrl.Wait_finish(12, 0)
   

        # 4) 低姿匍匐
        print(f">>> 低姿匍匐 {CRAWL_DURATION} 秒...")
        send_expanded_gait(ctrl, CRAWL_DURATION)
        print(">>> 低姿匍匐完成, 已恢复站立")

        # 5) 站立巩固
        print(">>> 站立巩固...")
        msg.mode = 12
        msg.gait_id = 0
        msg.contact = 0
        msg.duration = 0
        _send(ctrl, msg)
      

        # 6) 第二段小跑
        print(f">>> 第二段小跑前进, 速度 {TROT_SPEED}m/s, 持续 {TROT2_DURATION_BACK}s...")
        msg.mode = 11
        msg.gait_id = 10
        msg.vel_des = [TROT_SPEED, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        _send(ctrl, msg)
        time.sleep(TROT2_DURATION_BACK)

        print(">>> 停止小跑...")
        msg.vel_des = [0.0, 0.0, 0.0]
        _send(ctrl, msg)


    def do_change_sequence2(ctrl, msg, label):
            print(f"\n{'='*60}")
            print(f"  [{label}] 小跑 {TROT3_DURATION}s ({TROT_SPEED} m/s) → 低姿匍匐 {CRAWL2_DURATION}s → 小跑 {TROT4_DURATION}s")
            print(f"{'='*60}")

            # 1) 站立
            print(">>> 站立...")
            msg.mode = 12
            msg.gait_id = 0
            msg.contact = 0
            _send(ctrl, msg)
            ctrl.Wait_finish(12, 0)


            # 2) 第一段小跑
            print(f">>> 第一段小跑前进, 速度 {TROT_SPEED}m/s, 持续 {TROT3_DURATION}s...")
            msg.mode = 11
            msg.gait_id = 10
            msg.vel_des = [TROT_SPEED, 0.0, 0.0]
            msg.pos_des = [0.0, 0.0, 0.28]
            msg.step_height = [0.06, 0.06]
            msg.rpy_des = [0.0, 0.0, 0.0]
            msg.duration = 0
            _send(ctrl, msg)
            time.sleep(TROT3_DURATION)

            # 3) 停止小跑, 恢复站立
            print(">>> 停止小跑, 恢复站立...")
            msg.mode = 12
            msg.gait_id = 0
            msg.contact = 0
            msg.vel_des = [0.0, 0.0, 0.0]
            msg.duration = 0
            _send(ctrl, msg)
            ctrl.Wait_finish(12, 0)
    

            # 4) 低姿匍匐
            print(f">>> 低姿匍匐 {CRAWL2_DURATION} 秒...")
            send_expanded_gait(ctrl, CRAWL2_DURATION)
            print(">>> 低姿匍匐完成, 已恢复站立")

            # 5) 站立巩固
            print(">>> 站立巩固...")
            msg.mode = 12
            msg.gait_id = 0
            msg.contact = 0
            msg.duration = 0
            _send(ctrl, msg)
        

            # 6) 第二段小跑
            print(f">>> 第二段小跑前进, 速度 {TROT_SPEED}m/s, 持续 {TROT4_DURATION}s...")
            msg.mode = 11
            msg.gait_id = 10
            msg.vel_des = [TROT_SPEED, 0.0, 0.0]
            msg.pos_des = [0.0, 0.0, 0.28]
            msg.step_height = [0.06, 0.06]
            msg.rpy_des = [0.0, 0.0, 0.0]
            msg.duration = 0
            _send(ctrl, msg)
            time.sleep(TROT4_DURATION)

            print(">>> 停止小跑...")
            msg.vel_des = [0.0, 0.0, 0.0]
            _send(ctrl, msg)
   

    try:
        # ---- 转向 yaw=90° (turn_angle) ----
        print("\n>>> 原地转向至 yaw=90° ...")
        turn_to(90)
        time.sleep(0.5)
        turn_cleanup(lie_down=False)
        time.sleep(0.5)

        # ---- 执行 test_change 序列 1 (yaw=90°) ----
        ctrl1 = Robot_Ctrl()
        ctrl1.run()
        try:
            do_change_sequence(ctrl1, ctrl1.cmd_msg, "yaw=90°")
        finally:
            ctrl1.quit()
            time.sleep(0.5)

        # ---- 转向 yaw=-90° (turn_angle) ----
        print("\n>>> 原地转向至 yaw=-90° ...")
        turn_to(-90)
        time.sleep(0.5)
        turn_cleanup(lie_down=False)
        time.sleep(0.5)

        # ---- 执行 test_change 序列 2 (yaw=-90°) ----
        ctrl2 = Robot_Ctrl()
        ctrl2.run()
        try:
            do_change_sequence_back(ctrl2, ctrl2.cmd_msg, "yaw=-90°")
        finally:
            ctrl2.quit()

        # ============================================================
        # 段 4: GoToGoal 依次导航至 pos4.txt 剩余路径点 (2~N)
        # 跳过 stand_up，因为机器狗已处于站立状态
        # ============================================================
        nav2 = GoToGoal(max_speed=1.0, gait_id=10)
        nav2.tracker.start()
        time.sleep(0.5)
        nav2._calibrate_wz_sign()
        nav2.started = True
        try:
            nav2.start()
            for i, wp in enumerate(waypoints[1:], start=2):
                print(f"\n>>> 导航至第 {i} 个路径点 ({wp[0]:.4f}, {wp[1]:.4f}) ...")
                nav2.go_to(*wp)
            nav2.motion.stop()
            time.sleep(0.5)
            nav2.motion.quit()
            nav2.tracker.stop()
        except KeyboardInterrupt:
            nav2.motion.quit()
            nav2.tracker.stop()
            print("\n中断")
            return
        

        print("\n>>> 导航完成")

    except KeyboardInterrupt:
        print("\n中断, 安全趴下...")

    try:
        do_change_sequence2(ctrl1, ctrl1.cmd_msg, "yaw=90°")
    except KeyboardInterrupt:
        print("\n中断, 安全趴下...")


    print("退出")


if __name__ == '__main__':
    main()
