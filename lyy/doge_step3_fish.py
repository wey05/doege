#!/usr/bin/env python3
"""
doge_step3_fish.py - 第三赛段 双鱼眼融合循迹 + GT航点出口

核心逻辑:
  1. 左右鱼眼各自独立八邻域追踪黄线, 取置信度高者控制S弯循迹
  2. GroundTruth实时监测位置, 到达终点后自动转向下一阶段朝向
  3. 虚线检测作为备用出口判断

与 lyy/doge_step3.py 差异:
  - 用双鱼眼替代RGB
  - 加入GT航点出口(参考 grq/doge_step3.py)
"""

import os
import sys
import time
import math
from threading import Lock

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(CURRENT_DIR)
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from doge_base import DogeBase, stand_up, robot_control_cmd_lcmt
from eight_neighbor_tracker import EightNeighborTracker
from wyx.ground_truth_utils import GroundTruthTracker

# ============================================================
# 可调参数
# ============================================================
# GT终点航点(与 nav_path4.py 第一个点衔接)
GOAL_X = 3.06279
GOAL_Y = 7.20
GOAL_YAW_DEG = 90.0
GOAL_TOLERANCE = 0.5

# 鱼眼HSV黄色范围
YELLOW_LOWER = np.array([18, 60, 60])
YELLOW_UPPER = np.array([38, 255, 255])

# 八邻域追踪参数(鱼眼加强中线保持)
KP_LATERAL = 0.0060
KP_HEADING = 2.8
KD_HEADING = 0.50
KP_CURVE = 0.20

# 速度
BASE_SPEED = 0.35
MIN_SPEED = 0.15
MAX_SPEED = 0.50

# 丢线
LOST_LINE_THRESHOLD = 22

# 虚线出口(备用)
DASHED_EXIT_MIN_TIME = 6.0
EXIT_DRIVE_DURATION = 0.9

# 融合
CONF_SWITCH_HYSTERESIS = 0.02

# GT转向
HEADING_THRESHOLD = 0.52
TURN_RATE = 0.8
KP_HEADING_GT = 2.0


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle


class Stage3FishNavigator(DogeBase):
    def __init__(self):
        super().__init__(node_name='doge_step3_fish', camera_topic=None)

        self.bridge2 = CvBridge()

        # 左右追踪器
        self.tracker_r = EightNeighborTracker(
            image_width=640, image_height=480,
            color_lower=YELLOW_LOWER, color_upper=YELLOW_UPPER,
        )
        self.tracker_l = EightNeighborTracker(
            image_width=640, image_height=480,
            color_lower=YELLOW_LOWER, color_upper=YELLOW_UPPER,
        )
        for t in (self.tracker_r, self.tracker_l):
            t.Kp_lateral = KP_LATERAL
            t.Kp_heading = KP_HEADING
            t.Kd_heading = KD_HEADING
            t.Kp_curve = KP_CURVE
            t.Ki_integral = 0.0025
            t.steer_alpha = 0.7

        # 订阅左右鱼眼
        qos = rclpy.qos.QoSProfile(depth=1, reliability=rclpy.qos.QoSReliabilityPolicy.BEST_EFFORT)
        self._sub_r = self.create_subscription(Image, '/fisheye_camera_r/image_raw', self._cb_r, qos)
        self._sub_l = self.create_subscription(Image, '/fisheye_camera_l/image_raw', self._cb_l, qos)
        self.get_logger().info("已订阅左右鱼眼相机")

        # 追踪结果
        self.tr_r = None
        self.tr_l = None
        self.track_lock = Lock()

        self.lost_line_count = 0
        self.last_good_steer = 0.0
        self.active_side = 'R'

        self.dashed_frames = 0
        self.exit_candidate = False

        self.start_time = None
        self.task_done = False

        # GT
        self.gt = GroundTruthTracker()
        self.gt_started = False
        self.wz_sign = None
        self.exit_phase = None        # None='循迹', 'TURNING'='转向'
        self.turn_direction = None

        self.control_timer = self.create_timer(0.05, self.control_loop)

        cv2.namedWindow("Fish R", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Fish R", 640, 480)
        cv2.namedWindow("Fish L", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Fish L", 640, 480)

    def _ensure_gt(self):
        if not self.gt_started:
            self.gt.start()
            time.sleep(0.3)
            self.gt_started = True

    def _calibrate_wz_sign(self):
        self._ensure_gt()
        time.sleep(0.5)
        yaw_before = self.gt.get_yaw()
        self._send_motion(0.0, 0.3)
        time.sleep(0.6)
        self._send_motion(0.0, 0.0)
        time.sleep(0.4)
        yaw_after = self.gt.get_yaw()
        yaw_diff = normalize_angle(yaw_after - yaw_before)
        self.wz_sign = 1 if yaw_diff > 0 else -1
        self.get_logger().info(f"转向标定: wz>0 → yaw {'增加' if self.wz_sign>0 else '减少'}")

    def _check_goal_reached(self):
        x, y = self.gt.get_position_xy()
        dist = math.sqrt((GOAL_X - x)**2 + (GOAL_Y - y)**2)
        return dist < GOAL_TOLERANCE, dist

    def _cb_r(self, msg):
        try:
            img = self.bridge2.imgmsg_to_cv2(msg, 'bgr8')
            tr = self.tracker_r.process_frame(img)
            with self.track_lock:
                self.tr_r = tr
            dbg = tr['debug_image'].copy()
            gt_info = self._gt_overlay()
            cv2.putText(dbg, f"R conf={tr['confidence']:.2f} {gt_info}", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.imshow("Fish R", dbg)
            cv2.waitKey(1)
        except Exception:
            pass

    def _cb_l(self, msg):
        try:
            img = self.bridge2.imgmsg_to_cv2(msg, 'bgr8')
            tr = self.tracker_l.process_frame(img)
            with self.track_lock:
                self.tr_l = tr
            dbg = tr['debug_image'].copy()
            gt_info = self._gt_overlay()
            cv2.putText(dbg, f"L conf={tr['confidence']:.2f} {gt_info}", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.imshow("Fish L", dbg)
            cv2.waitKey(1)
        except Exception:
            pass

    def _gt_overlay(self):
        if not self.gt_started:
            return "GT:off"
        try:
            x, y = self.gt.get_position_xy()
            dist = math.sqrt((GOAL_X - x)**2 + (GOAL_Y - y)**2)
            return f"x={x:.1f} y={y:.1f} goal={dist:.2f}m"
        except Exception:
            return "GT:err"

    def _send_motion(self, vx, wz):
        self.lcm_msg.mode = 11
        self.lcm_msg.gait_id = 10
        self.lcm_msg.vel_des = [vx, 0.0, wz]
        self.lcm_msg.pos_des = [0.0, 0.0, 0.2]
        self.lcm_msg.step_height = [0.06, 0.06]
        self.lcm_msg.rpy_des = [-0.15, -0.3, 0.0]
        self.lcm_msg.value = 2
        self.lcm_msg.life_count += 1
        self.lcm_ctrl.Send_cmd(self.lcm_msg)

    def _send_turn_cmd(self, wz):
        self.lcm_msg.mode = 11
        self.lcm_msg.gait_id = 3
        self.lcm_msg.vel_des = [0.0, 0.0, wz]
        self.lcm_msg.pos_des = [0.0, 0.0, 0.22]
        self.lcm_msg.step_height = [0.08, 0.08]
        self.lcm_msg.rpy_des = [0.0, 0.0, 0.0]
        self.lcm_msg.value = 2
        self.lcm_msg.life_count += 1
        self.lcm_ctrl.Send_cmd(self.lcm_msg)

    def _drive_for(self, duration_s, vx, wz):
        end_t = time.time() + duration_s
        while time.time() < end_t and rclpy.ok():
            self._send_motion(vx, wz)
            time.sleep(0.05)

    def _pick_best(self):
        with self.track_lock:
            r = self.tr_r
            l = self.tr_l

        conf_r = r['confidence'] if r else 0.0
        conf_l = l['confidence'] if l else 0.0

        diff = conf_r - conf_l
        if self.active_side == 'R' and diff < -CONF_SWITCH_HYSTERESIS:
            self.active_side = 'L'
        elif self.active_side == 'L' and diff > CONF_SWITCH_HYSTERESIS:
            self.active_side = 'R'

        if self.active_side == 'R':
            return r, 'R'
        else:
            return l, 'L'

    def _execute_exit_turn(self):
        current_yaw = self.gt.get_yaw()
        target_yaw = math.radians(GOAL_YAW_DEG)
        heading_error = normalize_angle(target_yaw - current_yaw)

        if abs(heading_error) < math.radians(3):
            self._send_motion(0.0, 0.0)
            self.task_done = True
            self.exit_phase = None
            self.get_logger().info('=== 转向完成，第三赛段结束 ===')
            return

        if abs(heading_error) > HEADING_THRESHOLD:
            if self.turn_direction is None:
                self.turn_direction = 1 if heading_error > 0 else -1
            wz = self.wz_sign * TURN_RATE * self.turn_direction
        else:
            self.turn_direction = None
            wz = self.wz_sign * KP_HEADING_GT * heading_error

        wz = max(-1.5, min(1.5, wz))
        self._send_turn_cmd(wz)

    def control_loop(self):
        if self.task_done:
            return

        self._ensure_gt()

        # 转向阶段
        if self.exit_phase == 'TURNING':
            self._execute_exit_turn()
            return

        if self.start_time is None:
            self.start_time = time.time()

        tr, side = self._pick_best()
        if tr is None:
            return

        elapsed = time.time() - self.start_time
        conf = tr['confidence']
        steer_raw = tr['steer']
        curve = abs(tr['curvature'])
        line_type = tr['line_type']

        # GT终点检测(优先)
        reached, goal_dist = self._check_goal_reached()
        if reached:
            self.get_logger().info('=== 到达终点，开始转向 ===')
            self.stop()
            self.exit_phase = 'TURNING'
            self.turn_direction = None
            return

        # 弯道增压
        boost = 1.0 + curve * 80 if curve > 0.005 else 1.0
        steer = np.clip(steer_raw * boost, -0.45, 0.45)

        # 虚线检测(备用)
        if conf > 0.20 and line_type in ('dashed', 'partial_dashed'):
            self.dashed_frames += 1
        else:
            self.dashed_frames = max(0, self.dashed_frames - 1)

        if (not self.exit_candidate) and elapsed > DASHED_EXIT_MIN_TIME and self.dashed_frames >= 10:
            self.exit_candidate = True
            self.get_logger().info("=== 识别到出口虚线(备用) ===")

        if conf > 0.14:
            self.lost_line_count = 0
            self.last_good_steer = steer

            curve_penalty = min(0.65, curve * 120)
            heading_penalty = min(0.35, abs(tr['heading_error']) / 30.0)
            speed = BASE_SPEED * (1.0 - curve_penalty - heading_penalty)
            speed = float(np.clip(speed, 0.10, MAX_SPEED))

            self._send_motion(speed, steer)

        else:
            self.lost_line_count += 1

            if self.lost_line_count <= LOST_LINE_THRESHOLD:
                recovery_ratio = 1.0 - (self.lost_line_count / LOST_LINE_THRESHOLD)
                recovery_steer = self.last_good_steer * max(0.25, recovery_ratio)
                self._send_motion(0.08, recovery_steer)
            else:
                if self.exit_candidate and elapsed > 8.0:
                    self.get_logger().info("=== 出口持续丢线，越线结束(备用) ===")
                    self._drive_for(duration_s=EXIT_DRIVE_DURATION, vx=0.10, wz=0.0)
                    self.stop()
                    self.task_done = True
                    return

                search_turn = 0.12 if self.last_good_steer >= 0 else -0.12
                self._send_motion(0.05, search_turn)

        if self.get_clock().now().nanoseconds % int(1e9) < 50000000:
            x, y = self.gt.get_position_xy()
            goal_dist = math.sqrt((GOAL_X - x)**2 + (GOAL_Y - y)**2)
            self.get_logger().info(
                f"[{side}] x={x:.2f} y={y:.2f} goal={goal_dist:.2f}m "
                f"conf={conf:.2f} type={line_type} "
                f"vx={self.lcm_msg.vel_des[0]:.2f} wz={steer:+.3f} "
                f"lost={self.lost_line_count}")


def main(args=None):
    rclpy.init(args=args)
    nav = Stage3FishNavigator()
    msg = robot_control_cmd_lcmt()

    try:
        nav.get_logger().info("等待鱼眼图像...")
        start = time.time()
        while rclpy.ok():
            rclpy.spin_once(nav, timeout_sec=0.1)
            with nav.track_lock:
                if nav.tr_r is not None or nav.tr_l is not None:
                    break
            if time.time() - start > 15:
                nav.get_logger().error("超时未收到鱼眼图像")
                return

        nav.get_logger().info("=== 站立 ===")
        stand_up(nav.lcm_ctrl, msg)
        time.sleep(1.0)

        nav.get_logger().info("=== 标定转向 ===")
        nav._calibrate_wz_sign()
        time.sleep(0.5)

        nav.get_logger().info("=== 第三赛段 双鱼眼循迹+GT出口 ===")
        while rclpy.ok() and not nav.task_done:
            rclpy.spin_once(nav, timeout_sec=0.01)

        nav.get_logger().info("=== 完成 ===")
        time.sleep(0.5)

    except KeyboardInterrupt:
        nav.get_logger().info("中断")
    finally:
        cv2.destroyAllWindows()
        os._exit(0)


if __name__ == '__main__':
    main()
