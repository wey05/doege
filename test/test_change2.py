#!/usr/bin/env python3
"""
test_change2.py — Phase 2: turn + do_change_sequence2 (yaw=90° and yaw=-90°)

从 nav_path4.py Phase 2 独立提取:
  原地转向 → 小跑 → 低姿匍匐 → 小跑
  分别在 yaw=90° 和 yaw=-90° 方向执行。

用法:
    python3 test/test_change2.py
"""
import sys
import os
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from wyx.turn_angle import turn_to, cleanup as turn_cleanup
from test.test_low_stance_expand import Robot_Ctrl, send_expanded_gait


def _wrap_life(lc):
    lc = (lc + 1) % 256
    if lc > 127:
        lc -= 256
    return lc


def _send(ctrl, msg):
    msg.life_count = _wrap_life(msg.life_count)
    ctrl.Send_cmd(msg)


def do_change_sequence2(ctrl, msg, label,
                         trot_speed, trot1_dur, trot2_dur, crawl_dur):
    print(f"\n{'='*60}")
    print(f"  [{label}] 小跑 {trot1_dur}s ({trot_speed} m/s) → "
          f"低姿匍匐 {crawl_dur}s → 小跑 {trot2_dur}s")
    print(f"{'='*60}")

    # 1) 站立
    print(">>> 站立...")
    msg.mode = 12
    msg.gait_id = 0
    msg.contact = 0
    _send(ctrl, msg)
    ctrl.Wait_finish(12, 0)

    # 2) 第一段小跑
    print(f">>> 第一段小跑前进, 速度 {trot_speed}m/s, 持续 {trot1_dur}s...")
    msg.mode = 11
    msg.gait_id = 10
    msg.vel_des = [trot_speed, 0.0, 0.0]
    msg.pos_des = [0.0, 0.0, 0.28]
    msg.step_height = [0.06, 0.06]
    msg.rpy_des = [0.0, 0.0, 0.0]
    msg.duration = 0
    _send(ctrl, msg)
    time.sleep(trot1_dur)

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
    print(f">>> 低姿匍匐 {crawl_dur} 秒...")
    send_expanded_gait(ctrl, crawl_dur)
    print(">>> 低姿匍匐完成, 已恢复站立")

    # 5) 站立巩固
    print(">>> 站立巩固...")
    msg.mode = 12
    msg.gait_id = 0
    msg.contact = 0
    msg.duration = 0
    _send(ctrl, msg)

    # 6) 第二段小跑
    print(f">>> 第二段小跑前进, 速度 {trot_speed}m/s, 持续 {trot2_dur}s...")
    msg.mode = 11
    msg.gait_id = 10
    msg.vel_des = [trot_speed, 0.0, 0.0]
    msg.pos_des = [0.0, 0.0, 0.28]
    msg.step_height = [0.06, 0.06]
    msg.rpy_des = [0.0, 0.0, 0.0]
    msg.duration = 0
    _send(ctrl, msg)
    time.sleep(trot2_dur)

    print(">>> 停止小跑...")
    msg.vel_des = [0.0, 0.0, 0.0]
    _send(ctrl, msg)


def main():
    TROT_SPEED = 1.0
    CRAWL2_DURATION = 4

    print(f"\n{'='*60}")
    print(f"  Phase 2: do_change_sequence2 独立测试")
    print(f"  yaw=90° : 站立 → 匍匐 {CRAWL2_DURATION}s → 小跑 0.5s")
    print(f"  yaw=-90°: 小跑 0.5s → 匍匐 {CRAWL2_DURATION}s → 站立")
    print(f"{'='*60}")

    try:
        # ---- 转向 yaw=90° ----
        print("\n>>> 原地转向至 yaw=90° ...")
        turn_to(90)
        time.sleep(0.5)
        turn_cleanup(lie_down=False)
        time.sleep(0.5)

        ctrl1 = Robot_Ctrl()
        ctrl1.run()
        try:
            do_change_sequence2(ctrl1, ctrl1.cmd_msg, "yaw=90°",
                                TROT_SPEED, trot1_dur=0, trot2_dur=0.5,
                                crawl_dur=CRAWL2_DURATION)
        finally:
            ctrl1.quit()
            time.sleep(0.5)

        # ---- 转向 yaw=-90° ----
        print("\n>>> 原地转向至 yaw=-90° ...")
        turn_to(-90)
        time.sleep(0.5)
        turn_cleanup(lie_down=False)
        time.sleep(0.5)

        ctrl2 = Robot_Ctrl()
        ctrl2.run()
        try:
            do_change_sequence2(ctrl2, ctrl2.cmd_msg, "yaw=-90°",
                                TROT_SPEED, trot1_dur=0.5, trot2_dur=0,
                                crawl_dur=CRAWL2_DURATION)
        finally:
            ctrl2.quit()

    except KeyboardInterrupt:
        print("\n中断, 安全趴下...")

    print("退出")


if __name__ == '__main__':
    main()
