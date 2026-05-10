#!/usr/bin/env python3
"""
test_crawl_forward.py — 测试 crawl_forward（弯曲腿前进，低姿持续行走）

原理:
  不再使用 mode=62 + Usergait_List（有固定 duration 限制，到时就退出）
  而是直接用 mode=11 + TROT_MEDIUM (gait_id=3) + 低姿参数
  - height=0.1   (身体高度 0.1m)
  - step_h=0.015 (极低抬腿)
  - rpy=[0,-0.35,0] (前倾)
  - duration=0   (0=持续运行直到发送新指令)

测试场景:
  1. 站立 → crawl_forward 持续 10 秒 → 停止 → 站起 → 趴下
  （验证可以超过 mode=62 的 7.2 秒限制）
  2. 站立 → crawl_forward 持续 3 秒 → 停止 → 站起 → 趴下
  （验证正常起停）
"""
import sys
import time

sys.path.insert(0, '/home/doege')
from motion_list import MotionLib


def test_continuous_low_stance(duration_s=10.0):
    """
    测试低姿持续行走（mode=11 方案）

    对比 mode=62: 受 Usergait_List duration=7200 限制，最多 ~7.2s
    本方案: mode=11 + duration=0 → 可无限持续，直到主动 stop()
    """
    motion = MotionLib()

    try:
        print("\n" + "=" * 60)
        print(f"  测试低姿持续行走 {duration_s} 秒 (mode=11 + TROT_MEDIUM)")
        print(f"  对比 mode=62: 最长只能 7.2 秒")
        print("=" * 60 + "\n")

        # 1. 站立
        print(">>> 站立...")
        motion.stand_up()

        # 2. 低姿持续行走
        print(f">>> 开始低姿行走 (crawl_forward), 持续 {duration_s} 秒...")
        t0 = time.time()
        motion.crawl_forward(vx=0.15)

        while time.time() - t0 < duration_s:
            time.sleep(0.2)

        # 3. 停止
        print(">>> 停止...")
        motion.stop()
        time.sleep(1.0)

        # 4. 恢复站立（清除低姿态）
        print(">>> 站立...")
        motion.stand_up()

        # 5. 趴下
        print(">>> 趴下...")
        motion.lie_down()

        print(f"\n>>> 测试通过！低姿持续了 {duration_s} 秒（远超 mode=62 的 7.2s 限制）\n")
        return True

    except KeyboardInterrupt:
        print("\n中断测试，安全趴下...")
        motion.stop()
        time.sleep(0.5)
        motion.lie_down()
        return False

    finally:
        motion.quit()


def main():
    # 测试 1: 10 秒（超过 mode=62 的 7.2s 限制）
    ok = test_continuous_low_stance(duration_s=10.0)
    if not ok:
        sys.exit(1)

    time.sleep(2.0)

    # 测试 2: 短时间测试正常起停
    motion = MotionLib()
    try:
        print("=" * 60)
        print("  测试低姿行走 3 秒 (验证起停正常)")
        print("=" * 60 + "\n")

        motion.stand_up()
        print(">>> 低姿行走 3 秒...")
        motion.crawl_forward(vx=0.15)
        time.sleep(3.0)
        motion.stop()
        time.sleep(1.0)
        motion.stand_up()
        motion.lie_down()
        print("\n>>> 短时间测试通过\n")
    except KeyboardInterrupt:
        motion.stop()
        time.sleep(0.5)
        motion.lie_down()
    finally:
        motion.quit()


if __name__ == '__main__':
    main()