#!/usr/bin/env python3
"""
test_full.py — 综合测试流程
调用 motion_list.py 中的 API，依次测试：站立、多种步态行走、姿态控制、
预设动作、跳跃、横移、转弯等，最后趴下。
"""
import os
import sys
import time

PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, PROJECT_ROOT)
from motion_list import MotionLib, MotionMode, GaitId, MotionId, JumpId


def main():
    motion = MotionLib()

    try:
        # ===== 阶段 1: 站立准备 =====
        print("\n========== 阶段 1: 站立 ==========")
        motion.stand_up()
        time.sleep(1.0)

        # ===== 阶段 2: 中速踱步前进/后退 =====
        print("\n========== 阶段 2: 中速踱步前进 3秒 ==========")
        motion.trot_medium(vx=0.3)
        time.sleep(3.0)
        motion.stop()

        print(">>> 中速踱步后退 2秒")
        motion.trot_medium(vx=-0.2)
        time.sleep(2.0)
        motion.stop()

        # ===== 阶段 3: 快速小跑 =====
        print("\n========== 阶段 3: 快速小跑前进 2秒 ==========")
        motion.trot_fast(vx=1.0)
        time.sleep(2.0)
        motion.stop()

        # ===== 阶段 4: 慢速踱步 =====
        print("\n========== 阶段 4: 慢速踱步 2秒 ==========")
        motion.trot_slow(vx=0.2)
        time.sleep(2.0)
        motion.stop()

        # ===== 阶段 5: 自变频步态 =====
        print("\n========== 阶段 5: 自变频步态 2秒 ==========")
        motion.trot_auto(vx=0.5)
        time.sleep(2.0)
        motion.stop()

        # ===== 阶段 6: 四腿蹦跳 =====
        print("\n========== 阶段 6: 原地蹦跳 3秒 ==========")
        motion.pronk()
        time.sleep(3.0)
        motion.stop()

        print(">>> 蹦跳前进 2秒")
        motion.pronk(vx=0.3)
        time.sleep(2.0)
        motion.stop()

        # ===== 阶段 7: 四足跳跑 =====
        print("\n========== 阶段 7: 跳跑前进 2秒 ==========")
        motion.bound(vx=1.0)
        time.sleep(2.0)
        motion.stop()

        # ===== 阶段 8: 步行 =====
        print("\n========== 阶段 8: 步行 2秒 ==========")
        motion.walk(vx=0.2)
        time.sleep(2.0)
        motion.stop()

        # ===== 阶段 9: 转弯测试 =====
        print("\n========== 阶段 9: 转弯测试 ==========")
        print(">>> 左转 90度")
        motion.turn_left(90, yaw_rate=0.5)
        time.sleep(0.5)

        print(">>> 右转 90度")
        motion.turn_right(90, yaw_rate=0.5)
        time.sleep(0.5)

        # ===== 阶段 10: 横移测试 =====
        print("\n========== 阶段 10: 横移测试 ==========")
        print(">>> 左横移 0.5米")
        motion.strafe_left(0.5, speed=0.15)
        time.sleep(0.5)

        print(">>> 右横移 0.5米")
        motion.strafe_right(0.5, speed=0.15)
        time.sleep(0.5)

        # ===== 阶段 11: 按距离行走 =====
        print("\n========== 阶段 11: 按距离行走 ==========")
        print(">>> 前进 1米")
        motion.walk_forward(1.0, speed=0.3)
        time.sleep(0.5)

        print(">>> 后退 0.5米")
        motion.walk_backward(0.5, speed=0.2)
        time.sleep(0.5)

        # ===== 阶段 12: 姿态控制 =====
        print("\n========== 阶段 12: 姿态控制 ==========")
        print(">>> 抬头")
        motion.head_up(0.3)
        time.sleep(1.0)

        print(">>> 低头")
        motion.head_down(0.3)
        time.sleep(1.0)

        print(">>> 调高身体高度")
        motion.set_height(0.3)
        time.sleep(1.0)

        print(">>> 调低身体高度")
        motion.set_height(0.18)
        time.sleep(1.0)

        print(">>> 恢复中等高度")
        motion.set_height(0.25)
        time.sleep(1.0)

        # ===== 阶段 13: 预设动作 (mode=62) =====
        print("\n========== 阶段 13: 预设动作 ==========")

        print(">>> 伸懒腰")
        motion.stretch()
        time.sleep(1.0)

        print(">>> 摇头")
        motion.swing_head()
        time.sleep(1.0)

        print(">>> 扭臀")
        motion.swing_hip()
        time.sleep(1.0)

        print(">>> 坐下")
        motion.sit_down()
        time.sleep(1.0)

        print(">>> 握手")
        motion.shake_hand()
        time.sleep(1.0)

        print(">>> 芭蕾舞")
        motion.ballet()
        time.sleep(1.0)

        print(">>> 太空步")
        motion.moonwalk()
        time.sleep(1.0)

        print(">>> 俯卧撑")
        motion.push_up()
        time.sleep(1.0)

        # ===== 阶段 14: 跳跃 (mode=16) =====
        print("\n========== 阶段 14: 跳跃测试 ==========")

        print(">>> 原地跳高")
        motion.jump_up()
        time.sleep(1.0)

        print(">>> 前跳")
        motion.jump_forward()
        time.sleep(1.0)

        print(">>> 左旋跳")
        motion.jump_yaw_left()
        time.sleep(1.0)

        print(">>> 右旋跳")
        motion.jump_yaw_right()
        time.sleep(1.0)

        # ===== 阶段 15: 双腿站立 =====
        print("\n========== 阶段 15: 双腿站立 3秒 ==========")
        motion.two_leg_stand()
        time.sleep(3.0)

        # ===== 结束: 趴下 =====
        print("\n========== 结束: 趴下 ==========")
        motion.lie_down()
        print(">>> 综合测试完成")

    except KeyboardInterrupt:
        print("\n\n中断测试，安全趴下...")
        motion.lie_down()

    motion.quit()
    sys.exit()


if __name__ == '__main__':
    main()
