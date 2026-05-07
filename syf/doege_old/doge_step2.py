#!/usr/bin/env python3
"""
doge_step2.py - 仿真环境：起立 → 向左横移0.5m → 直行1.35m
基于 doge_base.py 封装
"""
import rclpy
import cv2
from doge_base import DogeBase, stand_up, robot_control_cmd_lcmt


def main(args=None):
    rclpy.init(args=args)
    nav = DogeBase(node_name='doge_step2')
    msg = robot_control_cmd_lcmt()

    try:
        nav.connect_camera()
        if not nav.wait_for_image():
            return

        nav.get_logger().info("=== 站立 ===")
        stand_up(nav.lcm_ctrl, msg)

        nav.get_logger().info("=== 向左横移 0.5 米 ===")
        nav.turn_right(90)



        nav.get_logger().info("=== 任务完成，停止运动 ===")
        nav.stop()

    except KeyboardInterrupt:
        nav.get_logger().info("用户中断")
    finally:
        nav.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
