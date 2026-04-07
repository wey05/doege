#!/usr/bin/env python3
"""
doge_step1.py - 仿真环境：起身通过石板路 + 黄色赛道线循迹
基于 doge_base.py 封装
"""
import rclpy
import cv2
import numpy as np
import time
from threading import Lock
from doge_base import DogeBase, stand_up, robot_control_cmd_lcmt


class StonePathNavigator(DogeBase):
    def __init__(self):
        super().__init__(node_name='doge_step1_navigator')

        self.image_width = 640
        self.image_height = 480
        self.roi_y = 300
        self.roi_height = 180
        self.target_x = self.image_width // 2

        self.lower_yellow = np.array([20, 80, 80])
        self.upper_yellow = np.array([35, 255, 255])

        self.steer_kp = 0.002
        self.smooth_error = 0.0
        self.last_valid_error = 0.0

        self.current_error = 0.0
        self.line_detected = False
        self.lock = Lock()

        self.debug_img = None
        self.debug_lock = Lock()

        self.lost_line_count = 0
        self.has_turned_85 = False
        self.task_done = False

        self.control_timer = self.create_timer(0.05, self.control_loop)

        cv2.namedWindow("Camera View", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Camera View", 640, 480)

    def image_callback(self, msg):
        if not self.running:
            return
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.latest_image = cv_image.copy()
            self.image_received = True
            center_x, error, detected, debug = self.process_image(cv_image)
            with self.lock:
                self.current_error = error
                self.line_detected = detected
                if detected:
                    self.last_valid_error = error
            with self.debug_lock:
                self.debug_img = debug
        except Exception as e:
            self.get_logger().error(f'图像处理失败: {str(e)}')

    def process_image(self, img):
        img = cv2.resize(img, (self.image_width, self.image_height))
        debug = img.copy()

        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower_yellow, self.upper_yellow)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        roi = mask[self.roi_y:self.roi_y + self.roi_height, :]

        cv2.rectangle(debug, (0, self.roi_y), (self.image_width, self.roi_y + self.roi_height), (0, 255, 0), 2)

        edges = cv2.Canny(roi, 50, 150)
        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if contours:
            rects = [cv2.boundingRect(cnt) for cnt in contours]
            centers = [(x + w / 2.0) for (x, _, w, _) in rects]
            sorted_idx = sorted(range(len(centers)), key=lambda i: abs(centers[i] - self.target_x))
            sel = sorted_idx[:2]
            contours = [contours[i] for i in sel]
            rects = [rects[i] for i in sel]

            if len(contours) >= 2:
                (x1, _, w1, _), (x2, _, w2, _) = rects[0], rects[1]
                left_edge = min(x1, x2)
                right_edge = max(x1 + w1, x2 + w2)
                center_x = (left_edge + right_edge) / 2.0
                error = (center_x - self.target_x) / (self.image_width / 2.0)

                cv2.rectangle(debug, (x1, self.roi_y), (x1 + w1, self.roi_y + self.roi_height), (0, 0, 255), 2)
                cv2.rectangle(debug, (x2, self.roi_y), (x2 + w2, self.roi_y + self.roi_height), (0, 0, 255), 2)
                cv2.line(debug, (int(center_x), self.roi_y), (int(center_x), self.roi_y + self.roi_height), (255, 0, 0), 2)
                cv2.line(debug, (self.target_x, self.roi_y), (self.target_x, self.roi_y + self.roi_height), (0, 255, 255), 2)

                self.smooth_error = 0.7 * self.smooth_error + 0.3 * error
                return center_x, self.smooth_error, True, debug

            elif len(contours) == 1:
                x, _, w, _ = rects[0]
                edge_center = x + w / 2.0
                if edge_center < self.image_width / 2:
                    center_x = edge_center + 150
                else:
                    center_x = edge_center - 150
                error = (center_x - self.target_x) / (self.image_width / 2.0)

                cv2.rectangle(debug, (x, self.roi_y), (x + w, self.roi_y + self.roi_height), (0, 0, 255), 2)
                cv2.circle(debug, (int(center_x), self.roi_y + self.roi_height // 2), 10, (255, 0, 0), -1)

                self.smooth_error = 0.7 * self.smooth_error + 0.3 * error
                return center_x, self.smooth_error, True, debug

        cv2.line(debug, (self.target_x, self.roi_y), (self.target_x, self.roi_y + self.roi_height), (0, 255, 255), 2)
        return self.target_x, self.last_valid_error * 0.7, False, debug

    def control_loop(self):
        if not self.running or not self.image_received or self.task_done:
            return

        with self.lock:
            error = self.current_error
            detected = self.line_detected

        with self.debug_lock:
            if self.debug_img is not None:
                display_img = self.debug_img.copy()
                if detected:
                    status_text = "TRACKING"
                    color = (0, 255, 0)
                else:
                    status_text = "LOST"
                    color = (0, 0, 255)
                cv2.putText(display_img, f"{status_text} err={error:.3f}", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
                cv2.imshow("Camera View", display_img)
                cv2.waitKey(1)

        if detected:
            self.lost_line_count = 0
            steer = np.clip(error * self.steer_kp, -0.15, 0.15)
            forward_speed = 0.3 * (1.0 - abs(error) * 0.3)
            forward_speed = max(forward_speed, 0.15)
        else:
            self.lost_line_count += 1
            if self.lost_line_count > 32 and not self.has_turned_85:
                self.get_logger().info("=== 视野中无黄线，停止并左转 90 度 ===")
                self.stop()
                self.turn_left(97)
                self.has_turned_85 = True
                self.task_done = True
                self.get_logger().info("=== 任务完成 ===")
                return
            steer = 0.0
            forward_speed = 0.3

        self.lcm_msg.mode = 11
        self.lcm_msg.gait_id = 3
        self.lcm_msg.vel_des = [forward_speed, 0.0, steer]
        self.lcm_msg.pos_des = [0.0, 0.0, 0.2]
        self.lcm_msg.step_height = [0.12, 0.12]
        self.lcm_msg.rpy_des = [-0.2, -0.4, 0.0]
        self.lcm_msg.value = 2
        self.lcm_msg.life_count += 1
        self.lcm_ctrl.Send_cmd(self.lcm_msg)

        if self.get_clock().now().nanoseconds % int(1e9) < 50000000:
            status = "TRACKING" if detected else "LOST"
            self.get_logger().info(f"[{status}] vx={forward_speed:.2f} wz={steer:.3f} err={error:.3f} lost={self.lost_line_count}")


def main(args=None):
    rclpy.init(args=args)
    nav = StonePathNavigator()
    msg = robot_control_cmd_lcmt()

    try:
        nav.connect_camera(callback=nav.image_callback)
        if not nav.wait_for_image():
            return

        nav.get_logger().info("=== 站立 ===")
        stand_up(nav.lcm_ctrl, msg)

        nav.get_logger().info("=== 左转13度 ===")
        nav.turn_left(15)

        nav.get_logger().info("=== 开始石板路循迹 ===")
        nav.walk_forward_distance(3.0)

        nav.get_logger().info("=== 左转13度 ===")
        nav.turn_left(97)

        nav.get_logger().info("=== 向前走 ===")
        nav.walk_forward_distance(0.8)

        nav.get_logger().info("=== 左移 ===")
        nav.strafe_left(0.5)

        nav.get_logger().info("=== 向前走 ===")
        nav.walk_forward_distance(2)

        nav.get_logger().info("=== 向右移动 ===")
        nav.strafe_right(0.35)

        nav.get_logger().info("=== 左转 ===")
        nav.turn_left(147)

        nav.get_logger().info("=== 向前走 ===")
        nav.walk_forward_distance(3)

        nav.get_logger().info("=== 右转 ===")
        nav.turn_right(132)

        nav.get_logger().info("=== 向前走 ===")
        nav.walk_forward_distance(3.2)

        nav.get_logger().info("=== 右转 ===")
        nav.turn_right(8)






        nav.get_logger().info("=== 任务完成，停止运动 ===")
        nav.stop()

    except KeyboardInterrupt:
        nav.get_logger().info("用户中断")
    finally:
        nav.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
