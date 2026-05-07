#!/usr/bin/env python3
"""
coke_bottle.py - 识别黑色圆柱体(可乐瓶)并走过去撞倒
低姿态行走：先用 mode=21 蹲低身体，再切入 mode=11 行走
"""
import rclpy
import cv2
import numpy as np
import time
from doge_base import DogeBase, stand_up, robot_control_cmd_lcmt

SEARCHING = 0
APPROACHING = 1
SPRINTING = 2
WALKING_FORWARD = 3
WALKING_BACKWARD = 4

BODY_HEIGHT_LOW = 0.16
PITCH_LOW = -0.2

FORWARD_DISTANCE = 4.5
BACKWARD_DISTANCE = 5.0
WALK_SPEED = 0.3


class CokeBottleHunter(DogeBase):
    def __init__(self):
        super().__init__(node_name='coke_bottle_hunter')

        self.image_width = 640
        self.image_height = 480

        self.lower_black = np.array([0, 0, 0])
        self.upper_black = np.array([180, 255, 80])

        self.min_bottle_area = 500
        self.target_x = self.image_width // 2
        self.approach_area_threshold = 8000
        self.center_tolerance = 0.08

        self.state = WALKING_FORWARD
        self.current_error = 0.0
        self.bottle_detected = False
        self.bottle_area = 0.0
        self.task_done = False
        self.debug_img = None
        self.sprint_start = 0
        self.sprint_duration = 9.0
        self.ready = False

        self.lock = __import__('threading').Lock()

        cv2.namedWindow("Coke Detector", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Coke Detector", 640, 480)

    def start_control_loop(self):
        self.control_timer = self.create_timer(0.05, self.control_loop)

    def image_callback(self, msg):
        if not self.running or self.task_done:
            return
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            error, detected, area, debug = self.detect_bottle(cv_image)
            with self.lock:
                self.current_error = error
                self.bottle_detected = detected
                self.bottle_area = area
            self.debug_img = debug
            self.image_received = True
        except Exception as e:
            self.get_logger().error(f'图像处理失败: {str(e)}')

    def detect_bottle(self, img):
        img = cv2.resize(img, (self.image_width, self.image_height))
        debug = img.copy()
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

        mask = cv2.inRange(hsv, self.lower_black, self.upper_black)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours = [c for c in contours if cv2.contourArea(c) > self.min_bottle_area]

        if not contours:
            cv2.line(debug, (self.target_x, 0), (self.target_x, self.image_height), (0, 255, 255), 1)
            cv2.putText(debug, "SEARCHING", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            return 0.0, False, 0.0, debug

        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        M = cv2.moments(largest)
        if M["m00"] == 0:
            return 0.0, False, 0.0, debug

        cx = int(M["m10"] / M["m00"])
        cy = int(M["m01"] / M["m00"])
        error = (cx - self.target_x) / (self.image_width / 2.0)

        x, y, w, h = cv2.boundingRect(largest)
        cv2.rectangle(debug, (x, y), (x + w, y + h), (0, 0, 255), 2)
        cv2.circle(debug, (cx, cy), 8, (0, 255, 0), -1)
        cv2.line(debug, (self.target_x, 0), (self.target_x, self.image_height), (0, 255, 255), 1)
        state_text = ["SEARCHING", "APPROACHING", "SPRINTING", "WALKING_FWD", "WALKING_BACK"][self.state]
        cv2.putText(debug, f"{state_text} area={area:.0f} err={error:.2f}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

        return error, True, area, debug

    def _lower_body(self):
        for _ in range(20):
            msg = robot_control_cmd_lcmt()
            msg.mode = 21
            msg.gait_id = 5
            msg.pos_des = [0.0, 0.0, BODY_HEIGHT_LOW]
            msg.rpy_des = [0.0, PITCH_LOW, 0.0]
            msg.duration = 1000
            self._life_count = (self._life_count + 1) % 127
            msg.life_count = self._life_count
            self.lcm_ctrl.Send_manual_cmd(msg)
            time.sleep(0.05)

    def _send_loco_cmd(self, vx, wz):
        msg = robot_control_cmd_lcmt()
        msg.mode = 11
        msg.gait_id = 3
        msg.vel_des = [vx, 0.0, wz]
        msg.pos_des = [0.0, 0.0, 0.0]
        msg.rpy_des = [0.0, PITCH_LOW, 0.0]
        msg.step_height = [0.04, 0.04]
        msg.value = 0
        msg.duration = 0
        self._life_count = (self._life_count + 1) % 127
        msg.life_count = self._life_count
        self.lcm_ctrl.Send_manual_cmd(msg)

    def control_loop(self):
        if not self.ready or not self.running or not self.image_received or self.task_done:
            return

        if self.state == WALKING_FORWARD:
            self._send_loco_cmd(WALK_SPEED, 0.0)
            return

        if self.state == WALKING_BACKWARD:
            self._send_loco_cmd(-WALK_SPEED, 0.0)
            return

        with self.lock:
            error = self.current_error
            detected = self.bottle_detected
            area = self.bottle_area

        if self.debug_img is not None:
            try:
                cv2.imshow("Coke Detector", self.debug_img)
                cv2.waitKey(1)
            except Exception:
                pass

        if self.state == SPRINTING:
            self._send_loco_cmd(0.5, 0.0)
            if time.time() - self.sprint_start > self.sprint_duration:
                self.task_done = True
                self.get_logger().info("=== 已撞击可乐瓶 ===")
            return

        if not detected:
            self.state = SEARCHING
            self._send_loco_cmd(0.0, 0.3)
            return

        if area > self.approach_area_threshold:
            self.state = SPRINTING
            self.sprint_start = time.time()
            self.get_logger().info(f"冲刺! area={area:.0f}")
            self._send_loco_cmd(0.5, 0.0)
            return

        self.state = APPROACHING
        abs_error = abs(error)
        if abs_error < self.center_tolerance:
            self._send_loco_cmd(0.3, 0.0)
        else:
            wz = np.clip(error * 0.8, -0.5, 0.5)
            vx = max(0.05, 0.15 * (1.0 - abs_error * 0.5))
            self._send_loco_cmd(vx, wz)

    def shutdown(self):
        self.task_done = True
        super().shutdown()


def main(args=None):
    rclpy.init(args=args)
    hunter = CokeBottleHunter()
    msg = robot_control_cmd_lcmt()

    try:
        hunter.connect_camera(callback=hunter.image_callback)
        if not hunter.wait_for_image():
            return

        hunter.get_logger().info("=== 站立 ===")
        stand_up(hunter.lcm_ctrl, msg)

        hunter.get_logger().info("=== 降低身体姿态 ===")
        hunter._lower_body()

        hunter.get_logger().info("=== 开始低姿态搜索可乐瓶 ===")
        hunter.ready = True
        hunter.start_control_loop()

        hunter.get_logger().info(f"=== 低姿态前进 {FORWARD_DISTANCE} 米 ===")
        hunter.state = WALKING_FORWARD
        forward_duration = FORWARD_DISTANCE / WALK_SPEED
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < forward_duration:
            rclpy.spin_once(hunter, timeout_sec=0.05)

        hunter.stop()
        hunter.get_logger().info(f"前进完成，开始低姿态倒退 {BACKWARD_DISTANCE} 米")
        hunter.state = WALKING_BACKWARD
        backward_duration = BACKWARD_DISTANCE / WALK_SPEED
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < backward_duration:
            rclpy.spin_once(hunter, timeout_sec=0.05)

        hunter.get_logger().info("=== 任务完成 ===")
        hunter.stop()

    except KeyboardInterrupt:
        hunter.get_logger().info("用户中断")
    finally:
        hunter.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
