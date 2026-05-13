#!/usr/bin/env python3
"""
test_move_custom.py — 自定义速度测试: 前进 0.6m/s + 左移 0.3m/s, 持续 5 秒
"""
import sys
import time

sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')
from robot_control_cmd_lcmt import robot_control_cmd_lcmt

from test_move_free import Robot_Ctrl, move_free, stand_up, stop, lie_down


def main():
    ctrl = Robot_Ctrl()
    ctrl.run()
    msg = robot_control_cmd_lcmt()

    try:
        print(">>> 站立...")
        stand_up(ctrl, msg)

        print(">>> 前进 0.6m/s + 左移 0.3m/s, 持续 5 秒...")
        move_free(ctrl, msg, vx=0.6, vy=0.3)
        time.sleep(5.0)

        print(">>> 停止...")
        stop(ctrl, msg)
        time.sleep(1.0)

        print(">>> 趴下...")
        lie_down(ctrl, msg)

        print(">>> 测试完成")

    except KeyboardInterrupt:
        print("\n中断")
        stop(ctrl, msg)
        time.sleep(0.5)
        lie_down(ctrl, msg)

    ctrl.quit()
    sys.exit()


if __name__ == '__main__':
    main()
