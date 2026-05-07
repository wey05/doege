#!/usr/bin/env python3
"""
test_crawl_forward.py — 测试弯曲腿前进功能 (趴着走)
使用 motion_list.py 中的 crawl_forward 和 crawl_walk 方法

测试内容:
1. 站立
2. 弯曲腿前进 5秒 (crawl_forward - locomotion 模式)
3. 弯曲腿前进 10秒 (crawl_walk - 自定义步态模式)
4. 趴下
"""
import sys
import time

sys.path.insert(0, '/home/doege')
from motion_list import MotionLib


def main():
    motion = MotionLib()

    try:
        # 1. 站立
        print(">>> [1/4] 站立...")
        motion.stand_up()

        # 2. 弯曲腿前进 5秒 (locomotion 模式)
        print(">>> [2/4] 弯曲腿前进 5秒 (crawl_forward - locomotion 模式)...")
        motion.crawl_forward(vx=0.15)
        time.sleep(5.0)
        motion.stop()
        time.sleep(1.0)

        # 3. 弯曲腿前进 10秒 (自定义步态模式)
        print(">>> [3/4] 弯曲腿前进 10秒 (crawl_walk - 自定义步态模式)...")
        motion.crawl_walk(duration_s=10.0)
        time.sleep(1.0)

        # 4. 趴下
        print(">>> [4/4] 趴下...")
        motion.lie_down()

        print(">>> 测试完成")

    except KeyboardInterrupt:
        print("\n中断测试，安全趴下...")
        motion.lie_down()

    motion.quit()
    sys.exit()


if __name__ == '__main__':
    main()
