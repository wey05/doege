#!/usr/bin/env python3
"""
doge_step3.py - S弯道(纯推算开环控制)
动作序列：
1. 站立起身
2. 一边直行一边右转弯85度
3. 直行3米
4. 一边直行一边左转弯85度
"""
import time
import math
import rclpy

from doge_base import DogeBase, stand_up, robot_control_cmd_lcmt


class OpenLoopSCurveNavigator(DogeBase):
    def __init__(self):
        super().__init__(node_name="doge_step3_openloop")

    def move_and_turn(self, vx, wz, angle_deg):
        """
        一边直行一边转向
        :param vx: 前进速度 (m/s)
        :param wz: 转向角速度 (rad/s)，正为左转，负为右转
        :param angle_deg: 需要转过的目标角度 (度)，正数
        """
        angle_rad = math.radians(abs(angle_deg))
        duration = angle_rad / abs(wz)
        
        direction = "左" if wz > 0 else "右"
        self.get_logger().info(f"一边直行(v={vx}m/s)一边向{direction}转({angle_deg}度), 持续时间: {duration:.2f}s")
        
        t0 = time.time()
        while time.time() - t0 < duration and rclpy.ok():
            self._send_vel_cmd(vx, 0.0, wz)
            time.sleep(0.05)
            
        self.stop()
        self.get_logger().info(f"向{direction}转向结束")


def main(args=None):
    rclpy.init(args=args)
    nav = OpenLoopSCurveNavigator()
    msg = robot_control_cmd_lcmt()

    try:
        # 1. 站立起身
        nav.get_logger().info("1. 准备站立起身...")
        stand_up(nav.lcm_ctrl, msg)
        time.sleep(1.0)

        # 2. 一边直行一边右转弯85度
        nav.get_logger().info("2. 开始：一边直行一边右转弯85度")
        # 前进速度0.2m/s，转向角速度 -0.3rad/s (右转)
        nav.move_and_turn(vx=0.27, wz=-0.35, angle_deg=80)
        time.sleep(0.5)

        # 2. 一边直行一边右转弯85度
        nav.get_logger().info("2. 开始：一边直行一边右转弯85度")
        # 前进速度0.2m/s，转向角速度 -0.3rad/s (右转)
        nav.move_and_turn(vx=0.3, wz=-0.2, angle_deg=20)
        time.sleep(0.5)


        # 3. 转过来之后直行3米
        nav.get_logger().info("3. 开始：直行3米")
        # 调用 doge_base 提供的直行方法
        nav.walk_forward_distance(distance_m=1.3, speed=0.3)
        time.sleep(0.5)


        # 2. 一边直行一边右转弯85度
        nav.get_logger().info("2. 开始：一边直行一边右转弯85度")
        # 前进速度0.2m/s，转向角速度 -0.3rad/s (右转)
        nav.move_and_turn(vx=0.3, wz=0.2, angle_deg=20)
        time.sleep(0.5)

        # 4. 然后一边直行一边左转弯85度
        nav.get_logger().info("4. 开始：一边直行一边左转弯85度")
        # 前进速度0.2m/s，转向角速度 0.3rad/s (左转)
        nav.move_and_turn(vx=0.27, wz=0.35, angle_deg=80)
        time.sleep(0.5)

        nav.get_logger().info("S弯道盲走任务完成！")

    except KeyboardInterrupt:
        nav.get_logger().info("用户中断")
    finally:
        nav.shutdown()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
