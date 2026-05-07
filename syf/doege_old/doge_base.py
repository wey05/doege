#!/usr/bin/env python3
"""
doge_base.py - CyberDog 基础运动控制库
封装 LCM 通信、相机订阅、基础运动指令（站立、左转、右转、直行、后退）
可被其他脚本 import 作为头文件使用
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import time
import math
from threading import Thread, Lock
import sys
sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')

import lcm
from robot_control_cmd_lcmt import robot_control_cmd_lcmt
from robot_control_response_lcmt import robot_control_response_lcmt


class Robot_Ctrl(object):
    def __init__(self, node=None):
        self.node = node
        self.rec_thread = Thread(target=self.rec_responce)
        self.send_thread = Thread(target=self.send_publish)
        self.lc_r = lcm.LCM("udpm://239.255.76.67:7667?ttl=255")
        self.lc_s = lcm.LCM("udpm://239.255.76.67:7671?ttl=255")
        self.cmd_msg = robot_control_cmd_lcmt()
        self.rec_msg = robot_control_cmd_lcmt()
        self.send_lock = Lock()
        self.delay_cnt = 0
        self.mode_ok = 0
        self.gait_ok = 0
        self.runing = 1
        self.auto_ignore_until = 0  # 在此时间之前，忽略自动控制命令

    def run(self):
        self.lc_r.subscribe("motion_control_cmd", self.msg_handler)
        self.send_thread.start()
        self.rec_thread.start()

    def msg_handler(self, channel, data):
        self.rec_msg = robot_control_cmd_lcmt().decode(data)
        self.mode_ok = self.rec_msg.mode
        self.gait_ok = self.rec_msg.gait_id

    def rec_responce(self):
        while self.runing:
            self.lc_r.handle()
            time.sleep(0.002)

    def Wait_finish(self, mode, gait_id):
        count = 0
        while self.runing and count < 200:
            if self.mode_ok == mode and self.gait_ok == gait_id:
                return True
            else:
                time.sleep(0.002)
                count += 1
        return False

    def send_publish(self):
        while self.runing:
            with self.send_lock:
                if self.delay_cnt > 20:
                    try:
                        self.cmd_msg.mode = max(-128, min(127, self.cmd_msg.mode))
                        self.cmd_msg.gait_id = max(-128, min(127, self.cmd_msg.gait_id))
                        self.cmd_msg.contact = max(-128, min(127, self.cmd_msg.contact))
                        self.cmd_msg.life_count = (self.cmd_msg.life_count + 1) % 127
                        self.cmd_msg.life_count = max(-128, min(127, self.cmd_msg.life_count))

                        self.lc_s.publish("robot_control_cmd", self.cmd_msg.encode())
                        self.delay_cnt = 0
                    except Exception as e:
                        if self.node:
                            self.node.get_logger().error(f"LCM publish error: {str(e)}")
                        self.delay_cnt = 0
                self.delay_cnt += 1
            time.sleep(0.005)

    def Send_cmd(self, msg):
        """自动控制命令（control_loop用），手动控制期间被忽略"""
        if time.time() < self.auto_ignore_until:
            return
        with self.send_lock:
            self.delay_cnt = 50
            self.cmd_msg = msg

    def Send_manual_cmd(self, msg):
        """手动控制命令（main函数用），优先级最高"""
        self.auto_ignore_until = time.time() + 0.15
        with self.send_lock:
            self.delay_cnt = 50
            self.cmd_msg = msg

    def quit(self):
        self.runing = 0
        self.rec_thread.join()
        self.send_thread.join()


def stand_up(ctrl, msg):
    msg.mode = 12
    msg.gait_id = 0
    msg.life_count += 1
    ctrl.Send_manual_cmd(msg)
    time.sleep(3.0)


class DogeBase(Node):
    def __init__(self, node_name='doge_base', camera_topic='/rgb_camera_sensor/image_raw'):
        super().__init__(node_name)

        self.lcm_ctrl = Robot_Ctrl(self)
        self.lcm_ctrl.run()

        self.lcm_msg = robot_control_cmd_lcmt()
        self.lcm_msg.mode = 11
        self.lcm_msg.gait_id = 3
        self.lcm_msg.vel_des = [0.0, 0.0, 0.0]
        self.lcm_msg.pos_des = [0.0, 0.0, 0.25]
        self.lcm_msg.step_height = [0.12, 0.12]
        self.lcm_msg.rpy_des = [0.0, 0.0, 0.0]
        self.lcm_msg.value = 2

        self.camera_topic = camera_topic
        self.bridge = CvBridge()
        self.latest_image = None
        self.image_received = False
        self.running = True

        self.image_width = 640
        self.image_height = 480

        self._camera_sub = None
        self._life_count = 0  # 独立追踪 life_count

    def connect_camera(self, callback=None, qos=None):
        if qos is None:
            qos = QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1
            )
        if callback is None:
            callback = self._image_callback
        self._camera_sub = self.create_subscription(
            Image, self.camera_topic,
            callback, qos
        )
        self.get_logger().info(f"已订阅相机话题: {self.camera_topic}")

    def wait_for_image(self, timeout_sec=15):
        self.get_logger().info("等待相机第一帧图像...")
        start = time.time()
        while rclpy.ok() and not self.image_received:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.time() - start > timeout_sec:
                self.get_logger().error(f"{timeout_sec}秒未收到图像！请检查话题名")
                return False
        self.get_logger().info("相机图像已就绪")
        return True

    def _image_callback(self, msg):
        if not self.running:
            return
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.latest_image = cv_image.copy()
            self.image_received = True
        except Exception as e:
            self.get_logger().error(f'图像处理失败: {str(e)}')

    def get_latest_image(self):
        if self.latest_image is not None:
            return self.latest_image.copy()
        return None

    def _send_vel_cmd(self, vx, vy, wz):
        # 创建独立消息，避免与 control_loop 共享 self.lcm_msg 导致字段被混写
        msg = robot_control_cmd_lcmt()
        msg.mode = 11
        msg.gait_id = 3
        msg.vel_des = [vx, vy, wz]
        msg.pos_des = [0.0, 0.0, 0.25]
        msg.step_height = [0.12, 0.12]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.value = 2
        self._life_count = (self._life_count + 1) % 127
        msg.life_count = self._life_count
        self.lcm_ctrl.Send_manual_cmd(msg)

    def stop(self):
        self.get_logger().info("停止运动")
        for _ in range(3):
            self._send_vel_cmd(0.0, 0.0, 0.0)
            time.sleep(0.05)
        self.get_logger().info("已停止")

    def turn_left(self, angle_deg, yaw_rate=0.5):
        angle_rad = math.radians(angle_deg)
        duration = angle_rad / yaw_rate * 1.1
        self.get_logger().info(f"左转 {angle_deg} 度, yaw_rate={yaw_rate:.2f}, duration={duration:.2f}s")

        steps = int(duration / 0.05)
        for _ in range(steps):
            self._send_vel_cmd(0.0, 0.0, yaw_rate)
            time.sleep(0.05)

        self._send_vel_cmd(0.0, 0.0, 0.0)
        self.get_logger().info("左转完成")

    def turn_right(self, angle_deg, yaw_rate=0.5):
        angle_rad = math.radians(angle_deg)
        duration = angle_rad / yaw_rate * 1.1
        self.get_logger().info(f"右转 {angle_deg} 度, yaw_rate={yaw_rate:.2f}, duration={duration:.2f}s")

        steps = int(duration / 0.05)
        for _ in range(steps):
            self._send_vel_cmd(0.0, 0.0, -yaw_rate)
            time.sleep(0.05)

        self._send_vel_cmd(0.0, 0.0, 0.0)
        self.get_logger().info("右转完成")

    def walk_forward_distance(self, distance_m, speed=0.3):
        duration = distance_m / speed
        self.get_logger().info(f"向前行走 {distance_m} 米, speed={speed:.2f}m/s, duration={duration:.2f}s")

        t0 = time.time()
        while time.time() - t0 < duration:
            self._send_vel_cmd(speed, 0.0, 0.0)
            time.sleep(0.05)

        self._send_vel_cmd(0.0, 0.0, 0.0)
        self.get_logger().info("前行完成")

    def walk_backward_distance(self, distance_m, speed=0.2):
        duration = distance_m / speed
        self.get_logger().info(f"向后行走 {distance_m} 米, speed={speed:.2f}m/s, duration={duration:.2f}s")

        t0 = time.time()
        while time.time() - t0 < duration:
            self._send_vel_cmd(-speed, 0.0, 0.0)
            time.sleep(0.05)

        self._send_vel_cmd(0.0, 0.0, 0.0)
        self.get_logger().info("后退完成")

    def _send_strafe_cmd(self, vy):
        # 创建独立消息，避免与 control_loop 共享 self.lcm_msg 导致字段被混写
        msg = robot_control_cmd_lcmt()
        msg.mode = 11
        msg.gait_id = 3
        msg.vel_des = [0.0, vy, 0.0]
        msg.pos_des = [0.0, 0.0, 0.25]
        msg.step_height = [0.15, 0.15]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.value = 2
        self._life_count = (self._life_count + 1) % 127
        msg.life_count = self._life_count
        self.lcm_ctrl.Send_manual_cmd(msg)

    def strafe_left(self, distance_m, speed=0.15):
        duration = distance_m / speed
        self.get_logger().info(f"向左横移 {distance_m} 米, speed={speed:.2f}m/s, duration={duration:.2f}s")

        t0 = time.time()
        while time.time() - t0 < duration:
            self._send_strafe_cmd(speed)
            time.sleep(0.05)

        self._send_vel_cmd(0.0, 0.0, 0.0)
        self.get_logger().info("左横移完成")

    def strafe_right(self, distance_m, speed=0.15):
        duration = distance_m / speed
        self.get_logger().info(f"向右横移 {distance_m} 米, speed={speed:.2f}m/s, duration={duration:.2f}s")

        t0 = time.time()
        while time.time() - t0 < duration:
            self._send_strafe_cmd(-speed)
            time.sleep(0.05)

        self._send_vel_cmd(0.0, 0.0, 0.0)
        self.get_logger().info("右横移完成")

    def shutdown(self):
        self.running = False
        self._send_vel_cmd(0.0, 0.0, 0.0)
        self.lcm_ctrl.quit()
        self.destroy_node()
        cv2.destroyAllWindows()
