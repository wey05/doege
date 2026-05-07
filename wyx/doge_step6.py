#!/usr/bin/env python3
import sys
import time

sys.path.insert(0, '/home/doege')
from motion_list import MotionLib

motion = MotionLib()

try:
    print(">>> 起立")
    motion.stand_up()

    print(">>> 向前跳远")
    motion.jump_forward()

    print(">>> 后退0.2米")
    motion.walk_backward(0.2)

    print(">>> 向右转145度")
    motion.turn_right(145)

    print(">>> 前进3米")
    motion.walk_forward(4)

    print(">>> 右转90度")
    motion.turn_right(130)

    print(">>> 前进2米")
    motion.walk_forward(2.6)

    print(">>> 右转45度")
    motion.turn_right(180)

    print(">>> 完成，趴下")
    motion.lie_down()

except KeyboardInterrupt:
    print("\n中断，安全趴下")
    motion.lie_down()

motion.quit()
