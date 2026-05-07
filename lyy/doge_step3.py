#!/usr/bin/env python3
"""
doge_step3.py - 第三赛段（曲线-直线-曲线）识别驱动版本

目标:
  1. 全程通过视觉识别进行赛道内循迹，不使用固定死路径。
  2. 通过虚线特征 + 持续丢线判断到达右上角出口。
  3. 终点阶段继续短距离前进，确保后腿越过出口虚线后再停车。
"""

import os
import sys
import time
from threading import Lock

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(CURRENT_DIR)
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

import cv2
import numpy as np
import rclpy

from doge_base import DogeBase, stand_up, robot_control_cmd_lcmt
from eight_neighbor_tracker import EightNeighborTracker


class Stage3Navigator(DogeBase):
    def __init__(self):
        super().__init__(node_name='doge_step3_navigator', camera_topic='/rgb_camera_sensor/image_raw')

        self.tracker = EightNeighborTracker(
            image_width=640,
            image_height=480,
            color_lower=np.array([20, 80, 80]),
            color_upper=np.array([35, 255, 255]),
        )

        # 第三赛段针对弯道适配的转向参数
        self.tracker.Kp_lateral = 0.0028
        self.tracker.Kp_heading = 2.0
        self.tracker.Kd_heading = 0.42
        self.tracker.Kp_curve = 0.10

        self.track_result = None
        self.track_lock = Lock()

        self.base_speed = 0.35
        self.min_speed = 0.15
        self.max_speed = 0.50

        self.lost_line_count = 0
        self.lost_line_threshold = 22
        self.last_good_steer = 0.0

        self.dashed_frames = 0
        self.exit_candidate = False
        self.exit_trigger_time = None

        self.start_time = None
        self.task_done = False

        self.control_timer = self.create_timer(0.05, self.control_loop)

        cv2.namedWindow("Stage3 Camera View", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Stage3 Camera View", 640, 480)

    def image_callback(self, msg):
        if not self.running:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.latest_image = cv_image.copy()
            self.image_received = True

            tr = self.tracker.process_frame(cv_image)
            with self.track_lock:
                self.track_result = tr

            debug_img = tr['debug_image'].copy()
            cv2.putText(
                debug_img,
                f"dash_frames={self.dashed_frames} exit={self.exit_candidate}",
                (10, 115),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 255),
                1,
            )
            cv2.imshow("Stage3 Camera View", debug_img)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(f'图像处理失败: {str(e)}')

    def _send_motion(self, vx, wz):
        self.lcm_msg.mode = 11
        self.lcm_msg.gait_id = 10  # TROT_FAST 快速小跑
        self.lcm_msg.vel_des = [vx, 0.0, wz]
        self.lcm_msg.pos_des = [0.0, 0.0, 0.2]
        self.lcm_msg.step_height = [0.06, 0.06]  # 快速步态用较小抬腿高度
        self.lcm_msg.rpy_des = [-0.15, -0.3, 0.0]  # 减小前倾适配快速步态
        self.lcm_msg.value = 2
        self.lcm_msg.life_count += 1
        self.lcm_ctrl.Send_cmd(self.lcm_msg)

    def _drive_for(self, duration_s, vx, wz):
        end_t = time.time() + duration_s
        while time.time() < end_t and rclpy.ok():
            self._send_motion(vx, wz)
            time.sleep(0.05)

    def control_loop(self):
        if not self.running or not self.image_received or self.task_done:
            return

        if self.start_time is None:
            self.start_time = time.time()

        with self.track_lock:
            tr = self.track_result

        if tr is None:
            return

        elapsed = time.time() - self.start_time
        conf = tr['confidence']
        steer = np.clip(tr['steer'], -0.25, 0.25)
        line_type = tr['line_type']

        # 出口提示: 在高置信下连续看到虚线特征
        if conf > 0.20 and line_type in ('dashed', 'partial_dashed'):
            self.dashed_frames += 1
        else:
            self.dashed_frames = max(0, self.dashed_frames - 1)

        if (not self.exit_candidate) and elapsed > 6.0 and self.dashed_frames >= 10:
            self.exit_candidate = True
            self.exit_trigger_time = time.time()
            self.get_logger().info("=== 识别到出口虚线特征，进入终点确认阶段 ===")

        if conf > 0.14:
            self.lost_line_count = 0
            self.last_good_steer = steer

            curve_penalty = min(0.55, abs(tr['curvature']) * 65)
            heading_penalty = min(0.35, abs(tr['heading_error']) / 35.0)
            speed = self.base_speed * (1.0 - curve_penalty - heading_penalty)
            speed = float(np.clip(speed, self.min_speed, self.max_speed))

            self._send_motion(speed, steer)

        else:
            self.lost_line_count += 1

            if self.lost_line_count <= self.lost_line_threshold:
                # 短时丢线: 沿历史转向缓慢前进，等待重新捕获赛道
                recovery_ratio = 1.0 - (self.lost_line_count / self.lost_line_threshold)
                recovery_steer = self.last_good_steer * max(0.25, recovery_ratio)
                self._send_motion(0.08, recovery_steer)
            else:
                # 长时丢线: 若已经进入出口确认阶段，则判定冲线成功并执行越线保障动作
                if self.exit_candidate and elapsed > 8.0:
                    self.get_logger().info(
                        "=== 出口区域持续丢线，执行越线保障前进并结束第三赛段 ==="
                    )
                    self._drive_for(duration_s=0.9, vx=0.10, wz=0.0)
                    self.stop()
                    self.task_done = True
                    return

                # 非终点场景的长时丢线，做小幅搜索而不是固定角度硬转
                search_turn = 0.12 if self.last_good_steer >= 0 else -0.12
                self._send_motion(0.05, search_turn)

        if self.get_clock().now().nanoseconds % int(1e9) < 50000000:
            status = "TRACK" if conf > 0.14 else "LOST"
            self.get_logger().info(
                f"[{status}] conf={conf:.2f} type={line_type} "
                f"vx={self.lcm_msg.vel_des[0]:.2f} wz={self.lcm_msg.vel_des[2]:+.3f} "
                f"lost={self.lost_line_count} dash={self.dashed_frames}"
            )


def main(args=None):
    rclpy.init(args=args)
    nav = Stage3Navigator()
    msg = robot_control_cmd_lcmt()

    try:
        nav.connect_camera(callback=nav.image_callback)
        if not nav.wait_for_image():
            return

        nav.get_logger().info("=== 站立 ===")
        stand_up(nav.lcm_ctrl, msg)
        time.sleep(1.0)

        nav.get_logger().info("=== 开始第三赛段：曲线-直线-曲线视觉循迹 ===")
        while rclpy.ok() and not nav.task_done:
            rclpy.spin_once(nav, timeout_sec=0.01)

        nav.get_logger().info("=== 第三赛段完成 ===")

    except KeyboardInterrupt:
        nav.get_logger().info("用户中断")
    finally:
        nav.shutdown()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
