#!/usr/bin/env python3
"""
doge_step3_fish2.py - 第三赛段 双鱼眼加权融合循迹 V2

与 fish 版差异:
  1. 置信度加权融合替代硬切换(消除跳变)
  2. 去除弯道人为增压(靠八邻域自身Kp_curve)
  3. 弯道减速更平缓(120→80)
  4. 整体速度略降(BASE=0.30 MAX=0.40)
  5. 终点容差放宽(0.7m)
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
GOAL_X = 3.02279
GOAL_Y = 7.70
GOAL_YAW_DEG = 90.0
GOAL_TOLERANCE = 0.7

YELLOW_LOWER = np.array([18, 60, 60])
YELLOW_UPPER = np.array([38, 255, 255])

KP_LATERAL = 0.0060
KP_HEADING = 2.8
KD_HEADING = 0.50
KP_CURVE = 0.20

BASE_SPEED = 0.30
MIN_SPEED = 0.12
MAX_SPEED = 0.40

LOST_LINE_THRESHOLD = 25

DASHED_EXIT_MIN_TIME = 6.0
EXIT_DRIVE_DURATION = 0.9

HEADING_THRESHOLD = 0.52
TURN_RATE = 0.8
KP_HEADING_GT = 2.0

CONF_MIN_STEER = 0.15       # 低于此置信度不参与加权


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle


def blend(a, b, wa, wb):
    """两值加权融合"""
    total = wa + wb
    if total < 1e-6:
        return 0.0
    return (a * wa + b * wb) / total


class Stage3FishNavigator(DogeBase):
    def __init__(self):
        super().__init__(node_name='doge_step3_fish2', camera_topic=None)

        self.bridge2 = CvBridge()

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

        qos = rclpy.qos.QoSProfile(depth=1, reliability=rclpy.qos.QoSReliabilityPolicy.BEST_EFFORT)
        self._sub_r = self.create_subscription(Image, '/fisheye_camera_r/image_raw', self._cb_r, qos)
        self._sub_l = self.create_subscription(Image, '/fisheye_camera_l/image_raw', self._cb_l, qos)
        self.get_logger().info("已订阅左右鱼眼")

        self.tr_r = None
        self.tr_l = None
        self.track_lock = Lock()

        self.lost_line_count = 0
        self.last_good_steer = 0.0
        self.last_good_speed = 0.0

        self.dashed_frames = 0
        self.exit_candidate = False

        self.start_time = None
        self.task_done = False

        self.gt = GroundTruthTracker()
        self.gt_started = False
        self.wz_sign = None
        self.exit_phase = None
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
        self.get_logger().info(f"转向标定: {'增加' if self.wz_sign>0 else '减少'}")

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
            return ""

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

    def _fuse(self):
        """置信度加权融合左右鱼眼结果, 输出平滑steer和综合conf"""
        with self.track_lock:
            r = self.tr_r
            l = self.tr_l

        if r is None and l is None:
            return None, None, 0.0

        conf_r = r['confidence'] if r else 0.0
        conf_l = l['confidence'] if l else 0.0
        steer_r = r['steer'] if r else 0.0
        steer_l = l['steer'] if l else 0.0
        curve_r = r['curvature'] if r else 0.0
        curve_l = l['curvature'] if l else 0.0
        heading_r = r['heading_error'] if r else 0.0
        heading_l = l['heading_error'] if l else 0.0
        type_r = r['line_type'] if r else 'solid'
        type_l = l['line_type'] if l else 'solid'

        # 低于阈值的不参与加权
        wr = conf_r if conf_r > CONF_MIN_STEER else 0.0
        wl = conf_l if conf_l > CONF_MIN_STEER else 0.0

        steer = blend(steer_r, steer_l, wr, wl)
        curve = blend(curve_r, curve_l, wr, wl)
        heading_err = blend(heading_r, heading_l, wr, wl)
        conf = max(conf_r, conf_l)
        line_type = type_r if conf_r >= conf_l else type_l

        # 构造兼容的结果字典
        fused = {
            'steer': steer,
            'confidence': conf,
            'curvature': curve,
            'heading_error': heading_err,
            'line_type': line_type,
        }
        side = 'R' if conf_r >= conf_l else 'L'
        return fused, side, conf_r + conf_l

    def _execute_exit_turn(self):
        current_yaw = self.gt.get_yaw()
        target_yaw = math.radians(GOAL_YAW_DEG)
        heading_error = normalize_angle(target_yaw - current_yaw)

        if abs(heading_error) < math.radians(3):
            self._send_motion(0.0, 0.0)
            self.task_done = True
            self.exit_phase = None
            self.get_logger().info('=== 转向完成 ===')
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
        try:
            self._control_loop_impl()
        except Exception as e:
            self.get_logger().error(f"control_loop 异常: {e}", exc_info=True)

    def _control_loop_impl(self):
        if self.task_done:
            return

        self._ensure_gt()

        if self.exit_phase == 'TURNING':
            self._execute_exit_turn()
            return

        if self.start_time is None:
            self.start_time = time.time()

        tr, side, total_conf = self._fuse()
        if tr is None:
            return

        elapsed = time.time() - self.start_time
        conf = tr['confidence']
        steer = float(np.clip(tr['steer'], -0.35, 0.35))
        curve = abs(tr['curvature'])
        line_type = tr['line_type']
        speed = 0.08

        reached, goal_dist = self._check_goal_reached()
        if reached:
            self.get_logger().info('=== 到达终点，开始转向 ===')
            self.stop()
            self.exit_phase = 'TURNING'
            self.turn_direction = None
            return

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

            curve_penalty = min(0.55, curve * 80)
            heading_penalty = min(0.35, abs(tr['heading_error']) / 35.0)
            speed = BASE_SPEED * (1.0 - curve_penalty - heading_penalty)
            speed = float(np.clip(speed, MIN_SPEED, MAX_SPEED))

            # 平滑滤波: 渐进变化, 防止速度跳变
            speed = 0.6 * self.last_good_speed + 0.4 * speed
            self.last_good_speed = speed

            self._send_motion(speed, steer)

        else:
            self.lost_line_count += 1
            self.last_good_speed = 0.0

            if self.lost_line_count <= LOST_LINE_THRESHOLD:
                recovery_ratio = 1.0 - (self.lost_line_count / LOST_LINE_THRESHOLD)
                recovery_steer = self.last_good_steer * max(0.3, recovery_ratio)
                self._send_motion(0.08, recovery_steer)
                speed = 0.08
            else:
                if self.exit_candidate and elapsed > 8.0:
                    self.get_logger().info("=== 出口持续丢线，越线结束(备用) ===")
                    self._drive_for(duration_s=EXIT_DRIVE_DURATION, vx=0.10, wz=0.0)
                    self.stop()
                    self.task_done = True
                    return

                search_turn = 0.12 if self.last_good_steer >= 0 else -0.12
                self._send_motion(0.05, search_turn)
                speed = 0.05

        if self.get_clock().now().nanoseconds % int(1e9) < 50000000:
            x, y = self.gt.get_position_xy()
            goal_dist = math.sqrt((GOAL_X - x)**2 + (GOAL_Y - y)**2)
            self.get_logger().info(
                f"[{side}] x={x:.2f} y={y:.2f} goal={goal_dist:.2f}m "
                f"conf={conf:.2f} tot={total_conf:.2f} vx={speed:.2f} wz={steer:+.3f}")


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
                nav.get_logger().error("超时")
                return

        nav.get_logger().info("=== 站立 ===")
        stand_up(nav.lcm_ctrl, msg)
        time.sleep(1.0)

        nav.get_logger().info("=== 标定转向 ===")
        nav._calibrate_wz_sign()
        time.sleep(0.5)

        nav.get_logger().info("=== 第三赛段 V2 开始 ===")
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
