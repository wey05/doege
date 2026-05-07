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

    print(">>> 向右转90度")
    motion.turn_right(90)

    print(">>> 前进3米")
    motion.walk_forward(3)

    print(">>> 完成，趴下")
    motion.lie_down()

except KeyboardInterrupt:
    print("\n中断，安全趴下")
    motion.lie_down()

motion.quit()