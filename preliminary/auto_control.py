#!/usr/bin/env python3
"""
auto_control.py - 全赛段自动编排器 (单进程版, LCM 不断线)
依次执行: Phase1(nav_path) → Phase2(鱼眼循迹) → Phase3(nav_path4) → Phase4(独木桥) → Phase5(nav_path6)

架构:
  - 单个进程, rclpy.init() 一次
  - 共享 MotionLib + GroundTruthTracker, LCM 心跳全程不断
  - Phase 2/4 内联取代子进程调用, 消除 LCM 断线导致的趴下
  - Phase 3 的步态变换序列使用独立的 Robot_Ctrl, 通过 quit/create 交替切换
"""
import os
import sys
import time
import math
from threading import Lock

PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))
CODE_ROOT = os.path.dirname(PROJECT_ROOT)
if CODE_ROOT not in sys.path:
    sys.path.insert(0, CODE_ROOT)
if os.path.join(CODE_ROOT, 'wyx') not in sys.path:
    sys.path.insert(0, os.path.join(CODE_ROOT, 'wyx'))

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu
from cv_bridge import CvBridge

from motion_list import MotionLib, GaitId
from wyx.ground_truth_utils import GroundTruthTracker
from eight_neighbor_tracker import EightNeighborTracker


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle


def load_waypoints(filepath):
    waypoints = []
    with open(filepath, 'r') as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split()
            waypoints.append((float(parts[0]), float(parts[1])))
    return waypoints


# ============================================================
# 共享资源: 一个进程一个实例
# ============================================================

_shared_motion = None
_shared_tracker = None
_shared_wz_sign = None
_shared_started = False


def _ensure_shared():
    global _shared_motion, _shared_tracker
    if _shared_motion is None:
        _shared_motion = MotionLib()
    if _shared_tracker is None:
        _shared_tracker = GroundTruthTracker()


def _start_shared():
    global _shared_started
    if _shared_started:
        return
    _ensure_shared()
    _shared_tracker.start()
    time.sleep(0.5)
    _shared_motion.stand_up()
    time.sleep(0.5)
    _shared_started = True


def _calibrate_shared(gait_id=10):
    global _shared_wz_sign
    _ensure_shared()
    _, _, yaw_before = _read_gt()
    _shared_motion.move(gait_id, vx=0.0, wz=0.3)
    time.sleep(0.6)
    _shared_motion.move(gait_id, vx=0.0, wz=0.0)
    time.sleep(0.4)
    _, _, yaw_after = _read_gt()
    yaw_diff = normalize_angle(yaw_after - yaw_before)
    _shared_wz_sign = 1 if yaw_diff > 0 else -1
    print(f">>> 标定: wz_sign={_shared_wz_sign}")
    return _shared_wz_sign


def _read_gt():
    _ensure_shared()
    x, y = _shared_tracker.get_position_xy()
    yaw = _shared_tracker.get_yaw()
    return x, y, yaw


def _quit_shared():
    global _shared_motion, _shared_tracker, _shared_wz_sign, _shared_started
    if _shared_motion is not None:
        _shared_motion.stop()
        _shared_motion.quit()
        _shared_motion = None
    if _shared_tracker is not None:
        _shared_tracker.stop()
        _shared_tracker = None
    _shared_wz_sign = None
    _shared_started = False


# ============================================================
# ROS2 辅助节点: 相机/IMU 订阅
# ============================================================

class SensorNode(Node):
    def __init__(self):
        super().__init__('auto_control_sensors')
        self.bridge = CvBridge()

        # 鱼眼图像
        self.img_r = None
        self.img_l = None
        self.img_lock = Lock()
        qos_img = rclpy.qos.QoSProfile(depth=1, reliability=rclpy.qos.QoSReliabilityPolicy.BEST_EFFORT)
        self._sub_r = self.create_subscription(Image, '/fisheye_camera_r/image_raw', self._cb_r, qos_img)
        self._sub_l = self.create_subscription(Image, '/fisheye_camera_l/image_raw', self._cb_l, qos_img)

        # IMU
        self.imu_roll = 0.0
        self._imu_sub = self.create_subscription(
            Imu, '/imu', self._cb_imu,
            rclpy.qos.QoSProfile(depth=1, reliability=rclpy.qos.QoSReliabilityPolicy.BEST_EFFORT))

        self.get_logger().info("SensorNode: 鱼眼+IMU 已订阅")

    def _cb_r(self, msg):
        try:
            self.img_r = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            pass

    def _cb_l(self, msg):
        try:
            self.img_l = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            pass

    def _cb_imu(self, msg):
        q = msg.orientation
        sinr = 2.0 * (q.w * q.x + q.y * q.z)
        cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        self.imu_roll = math.atan2(sinr, cosr)

    def get_images(self):
        with self.img_lock:
            return self.img_r, self.img_l


# ============================================================
# 通用导航函数
# ============================================================

def navigate_to(target_x, target_y, max_speed=0.6, gait_id=10,
                distance_tol=0.05, turn_rate=0.8, max_yaw_rate=1.5,
                kp_heading=2.0, kp_distance=1.0, heading_threshold=0.52,
                verbose=True):
    global _shared_wz_sign
    if _shared_wz_sign is None:
        _calibrate_shared(gait_id)
    wz_sign = _shared_wz_sign

    if verbose:
        print(f">>> 导航至 ({target_x:.2f}, {target_y:.2f})")
    while rclpy.ok():
        x, y, yaw = _read_gt()
        dx = target_x - x
        dy = target_y - y
        distance = math.sqrt(dx * dx + dy * dy)

        if distance < distance_tol:
            _shared_motion.stop()
            if verbose:
                print(f">>> 到达 ({x:.2f}, {y:.2f}) dist={distance:.3f}m")
            return

        target_angle = math.atan2(dy, dx)
        heading_error = normalize_angle(target_angle - yaw)
        raw_diff = target_angle - yaw

        if abs(heading_error) > heading_threshold:
            if abs(raw_diff) > math.pi:
                turn_dir = -1 if raw_diff > 0 else 1
            else:
                turn_dir = 1 if raw_diff > 0 else -1
            vx = 0.0
            wz = wz_sign * turn_rate * turn_dir
            wz = max(-max_yaw_rate, min(max_yaw_rate, wz))
        else:
            vx = min(kp_distance * distance, max_speed)
            wz = wz_sign * kp_heading * heading_error
            wz = max(-max_yaw_rate, min(max_yaw_rate, wz))

        _shared_motion.move(gait_id, vx=vx, wz=wz)

        if verbose:
            print(f"  ({x:+.2f},{y:+.2f}) yaw={math.degrees(yaw):+.1f} "
                  f"dist={distance:.2f}m vx={vx:.2f} wz={wz:.2f}")

        time.sleep(0.05)


def navigate_path(waypoints, **kwargs):
    for i, (wx, wy) in enumerate(waypoints):
        print(f"\n>>> [{i + 1}/{len(waypoints)}] → ({wx:.4f}, {wy:.4f})")
        navigate_to(wx, wy, **kwargs)


def turn_to_heading(target_yaw_deg, gait_id=10, turn_rate=0.8, max_yaw_rate=1.5,
                    kp=3.0, slow_threshold=math.radians(15),
                    angle_tol=math.radians(0.5), verbose=True):
    global _shared_wz_sign
    if _shared_wz_sign is None:
        _calibrate_shared(gait_id)
    wz_sign = _shared_wz_sign
    target_yaw = math.radians(target_yaw_deg)

    if verbose:
        print(f">>> 转向 {target_yaw_deg:.1f}°")
    while rclpy.ok():
        _, _, yaw = _read_gt()
        remaining = normalize_angle(target_yaw - yaw)

        if abs(remaining) < angle_tol:
            _shared_motion.stop()
            if verbose:
                print(f">>> 到达 yaw={math.degrees(yaw):.1f}° 误差={math.degrees(remaining):.1f}°")
            return

        if abs(remaining) > slow_threshold:
            direction = 1 if remaining > 0 else -1
            wz = wz_sign * turn_rate * direction
            wz = max(-max_yaw_rate, min(max_yaw_rate, wz))
        else:
            wz = wz_sign * kp * remaining
            wz = max(-max_yaw_rate, min(max_yaw_rate, wz))

        _shared_motion.move(gait_id, vx=0.0, wz=wz)

        if verbose:
            print(f"  yaw={math.degrees(yaw):+.1f}° 剩余={math.degrees(remaining):+.1f}°")

        time.sleep(0.05)


# ============================================================
# Phase 1: nav_path — 导航 pos.txt
# ============================================================

def phase_1_nav_path():
    print("\n" + "=" * 60)
    print("  Phase 1: nav_path (pos.txt)")
    print("=" * 60)

    pos_file = os.path.join(CODE_ROOT, 'wyx', 'pos.txt')
    waypoints = load_waypoints(pos_file)
    print(f"加载 {len(waypoints)} 个航点")

    _start_shared()
    _calibrate_shared(gait_id=10)

    print(">>> 首点慢速...")
    navigate_to(*waypoints[0], max_speed=0.4, gait_id=10)

    print(">>> 剩余航点...")
    navigate_path(waypoints[1:], max_speed=1.0, gait_id=10)

    _shared_motion.stop()
    print(">>> Phase 1 完成")


# ============================================================
# Phase 2: 双鱼眼循迹 (内联, 使用共享 MotionLib)
# ============================================================

GOAL_X = 2.8723
GOAL_Y = 7.1633
GOAL_YAW_DEG = 171.58
GOAL_TOLERANCE = 0.3

YELLOW_LOWER = np.array([18, 60, 60])
YELLOW_UPPER = np.array([38, 255, 255])

KP_LATERAL = 0.0060
KP_HEADING_FISH = 2.8
KD_HEADING_FISH = 0.50
KP_CURVE = 0.20
KI_INTEGRAL = 0.0025
STEER_ALPHA = 0.7

BASE_SPEED = 0.35
MAX_SPEED_FISH = 0.50
LOST_LINE_THRESHOLD = 22
DASHED_EXIT_MIN_TIME = 6.0
EXIT_DRIVE_DURATION = 0.9
CONF_SWITCH_HYSTERESIS = 0.02
HEADING_THRESHOLD_FISH = 0.52
TURN_RATE_FISH = 0.8
KP_HEADING_GT = 2.0


def phase_2_fisheye(sensor_node):
    print("\n" + "=" * 60)
    print("  Phase 2: 双鱼眼循迹 + GT出口")
    print("=" * 60)

    global _shared_wz_sign

    tracker_r = EightNeighborTracker(
        image_width=640, image_height=480,
        color_lower=YELLOW_LOWER, color_upper=YELLOW_UPPER)
    tracker_l = EightNeighborTracker(
        image_width=640, image_height=480,
        color_lower=YELLOW_LOWER, color_upper=YELLOW_UPPER)
    for t in (tracker_r, tracker_l):
        t.Kp_lateral = KP_LATERAL
        t.Kp_heading = KP_HEADING_FISH
        t.Kd_heading = KD_HEADING_FISH
        t.Kp_curve = KP_CURVE
        t.Ki_integral = KI_INTEGRAL
        t.steer_alpha = STEER_ALPHA

    # 等待鱼眼图像
    print(">>> 等待鱼眼图像...")
    t0 = time.time()
    while rclpy.ok():
        rclpy.spin_once(sensor_node, timeout_sec=0.1)
        img_r, img_l = sensor_node.get_images()
        if img_r is not None or img_l is not None:
            break
        if time.time() - t0 > 15:
            print("超时未收到鱼眼图像")
            return

    # 标定转向
    print(">>> 标定转向...")
    _, _, yaw_before = _read_gt()
    _shared_motion.move(10, vx=0.0, wz=0.3)
    time.sleep(0.6)
    _shared_motion.move(10, vx=0.0, wz=0.0)
    time.sleep(0.4)
    _, _, yaw_after = _read_gt()
    yaw_diff = normalize_angle(yaw_after - yaw_before)
    _shared_wz_sign = 1 if yaw_diff > 0 else -1
    print(f"wz_sign={_shared_wz_sign}")

    # 状态变量
    last_heading_error = 0.0
    integral_error = 0.0
    last_steer = 0.0
    lost_line_count = 0
    last_good_steer = 0.0
    active_side = 'R'
    dashed_frames = 0
    exit_candidate = False
    start_time = time.time()
    task_done = False
    exit_phase = None
    turn_direction = None

    cv2.namedWindow("Fish R", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Fish R", 640, 480)
    cv2.namedWindow("Fish L", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Fish L", 640, 480)

    print(">>> 开始循迹...")

    while rclpy.ok() and not task_done:
        rclpy.spin_once(sensor_node, timeout_sec=0.01)
        img_r, img_l = sensor_node.get_images()

        # 处理左右图像
        tr_r = tracker_r.process_frame(img_r) if img_r is not None else None
        tr_l = tracker_l.process_frame(img_l) if img_l is not None else None

        # 显示
        if tr_r is not None:
            dbg = tr_r['debug_image'].copy()
            x, y = _shared_tracker.get_position_xy()
            dist = math.sqrt((GOAL_X - x)**2 + (GOAL_Y - y)**2)
            cv2.putText(dbg, f"R conf={tr_r['confidence']:.2f} goal={dist:.2f}m", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.imshow("Fish R", dbg)
        if tr_l is not None:
            dbg = tr_l['debug_image'].copy()
            x, y = _shared_tracker.get_position_xy()
            dist = math.sqrt((GOAL_X - x)**2 + (GOAL_Y - y)**2)
            cv2.putText(dbg, f"L conf={tr_l['confidence']:.2f} goal={dist:.2f}m", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.imshow("Fish L", dbg)
        cv2.waitKey(1)

        # 选择最佳追踪器
        conf_r = tr_r['confidence'] if tr_r else 0.0
        conf_l = tr_l['confidence'] if tr_l else 0.0
        diff = conf_r - conf_l
        if active_side == 'R' and diff < -CONF_SWITCH_HYSTERESIS:
            active_side = 'L'
        elif active_side == 'L' and diff > CONF_SWITCH_HYSTERESIS:
            active_side = 'R'
        tr = tr_r if active_side == 'R' else tr_l
        if tr is None:
            continue

        elapsed = time.time() - start_time

        # 转向阶段
        if exit_phase == 'TURNING':
            current_yaw = _shared_tracker.get_yaw()
            target_yaw = math.radians(GOAL_YAW_DEG)
            heading_err = normalize_angle(target_yaw - current_yaw)

            if abs(heading_err) < math.radians(3):
                _shared_motion.move(10, vx=0.0, wz=0.0)
                task_done = True
                print(">>> 转向完成, Phase 2 结束")
                break

            if abs(heading_err) > HEADING_THRESHOLD_FISH:
                if turn_direction is None:
                    turn_direction = 1 if heading_err > 0 else -1
                wz = _shared_wz_sign * TURN_RATE_FISH * turn_direction
            else:
                turn_direction = None
                wz = _shared_wz_sign * KP_HEADING_GT * heading_err
            wz = max(-1.5, min(1.5, wz))
            _shared_motion.move(3, vx=0.0, wz=wz, height=0.22, step_h=0.08)
            continue

        # GT 终点检测
        x, y = _shared_tracker.get_position_xy()
        if math.sqrt((GOAL_X - x)**2 + (GOAL_Y - y)**2) < GOAL_TOLERANCE:
            print(">>> 到达终点, 开始转向...")
            _shared_motion.stop()
            exit_phase = 'TURNING'
            turn_direction = None
            continue

        # 循迹控制
        conf = tr['confidence']
        steer_raw = tr['steer']
        curve = abs(tr['curvature'])
        line_type = tr['line_type']

        boost = 1.0 + curve * 80 if curve > 0.005 else 1.0
        steer = float(np.clip(steer_raw * boost, -0.45, 0.45))

        # 虚线检测
        if conf > 0.20 and line_type in ('dashed', 'partial_dashed'):
            dashed_frames += 1
        else:
            dashed_frames = max(0, dashed_frames - 1)

        if (not exit_candidate) and elapsed > DASHED_EXIT_MIN_TIME and dashed_frames >= 10:
            exit_candidate = True
            print(">>> 识别到出口虚线(备用)")

        if conf > 0.14:
            lost_line_count = 0
            last_good_steer = steer

            curve_penalty = min(0.65, curve * 120)
            heading_penalty = min(0.35, abs(tr['heading_error']) / 30.0)
            speed = BASE_SPEED * (1.0 - curve_penalty - heading_penalty)
            speed = float(np.clip(speed, 0.10, MAX_SPEED_FISH))

            _shared_motion.move(10, vx=speed, wz=steer,
                                height=0.2, step_h=0.06, rpy=[-0.15, -0.3, 0.0])
        else:
            lost_line_count += 1
            if lost_line_count <= LOST_LINE_THRESHOLD:
                ratio = 1.0 - (lost_line_count / LOST_LINE_THRESHOLD)
                recovery_steer = last_good_steer * max(0.25, ratio)
                _shared_motion.move(10, vx=0.08, wz=recovery_steer,
                                    height=0.2, step_h=0.06, rpy=[-0.15, -0.3, 0.0])
            else:
                if exit_candidate and elapsed > 8.0:
                    print(">>> 出口持续丢线, 越线结束(备用)")
                    end_t = time.time() + EXIT_DRIVE_DURATION
                    while time.time() < end_t:
                        _shared_motion.move(10, vx=0.10, wz=0.0,
                                            height=0.2, step_h=0.06, rpy=[-0.15, -0.3, 0.0])
                        time.sleep(0.05)
                    _shared_motion.stop()
                    task_done = True
                    break

                search_turn = 0.12 if last_good_steer >= 0 else -0.12
                _shared_motion.move(10, vx=0.05, wz=search_turn,
                                    height=0.2, step_h=0.06, rpy=[-0.15, -0.3, 0.0])

    _shared_motion.stop()
    cv2.destroyAllWindows()
    print(">>> Phase 2 完成")


# ============================================================
# Phase 3: nav_path4 — 导航 pos4 + 步态变换
# (使用独立的 LCM 交替切换, 不依赖共享 MotionLib)
# ============================================================

def _send(ctrl, msg):
    msg.life_count = (msg.life_count + 1) % 256
    if msg.life_count > 127:
        msg.life_count -= 256
    ctrl.Send_cmd(msg)


def crawl_sequence(ctrl, msg, label,
                   trot1_dur, crawl_dur, trot2_dur,
                   trot_speed=1.0, gait_id=10):
    print(f"\n{'=' * 60}")
    print(f"  [{label}] 小跑 {trot1_dur}s → 低姿 {crawl_dur}s → 小跑 {trot2_dur}s")
    print(f"{'=' * 60}")

    print(">>> 确保站立...")
    msg.mode = 12
    msg.gait_id = 0
    msg.contact = 0
    _send(ctrl, msg)
    ctrl.Wait_finish(12, 0)

    if trot1_dur > 0:
        print(f">>> 第一段小跑 {trot_speed}m/s {trot1_dur}s...")
        msg.mode = 11
        msg.gait_id = gait_id
        msg.vel_des = [trot_speed, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        _send(ctrl, msg)
        time.sleep(trot1_dur)

    print(">>> 停止小跑...")
    msg.mode = 12
    msg.gait_id = 0
    msg.contact = 0
    msg.vel_des = [0.0, 0.0, 0.0]
    msg.duration = 0
    _send(ctrl, msg)
    ctrl.Wait_finish(12, 0)

    if crawl_dur > 0:
        from test.test_low_stance_expand import send_expanded_gait
        print(f">>> 低姿匍匐 {crawl_dur}s...")
        send_expanded_gait(ctrl, crawl_dur)
        print(">>> 低姿完成")

    print(">>> 站立巩固...")
    msg.mode = 12
    msg.gait_id = 0
    msg.contact = 0
    msg.duration = 0
    _send(ctrl, msg)
    ctrl.Wait_finish(12, 0)

    if trot2_dur > 0:
        print(f">>> 第二段小跑 {trot_speed}m/s {trot2_dur}s...")
        msg.mode = 11
        msg.gait_id = gait_id
        msg.vel_des = [trot_speed, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        _send(ctrl, msg)
        time.sleep(trot2_dur)

    print(">>> 停止...")
    msg.vel_des = [0.0, 0.0, 0.0]
    _send(ctrl, msg)


def phase_3_nav_path4():
    print("\n" + "=" * 60)
    print("  Phase 3: nav_path4 (pos4 + 步态变换)")
    print("=" * 60)

    # 使用独立的 GoToGoal / TurnController / Robot_Ctrl, quit/create 交替
    from wyx.go_to_goal import GoToGoal
    from wyx.turn_angle import turn_to, cleanup as turn_cleanup
    from test.test_low_stance_expand import Robot_Ctrl

    pos_file = os.path.join(CODE_ROOT, 'wyx', 'pos4.txt')
    waypoints = load_waypoints(pos_file)
    p1 = waypoints[0]
    print(f"加载 {len(waypoints)} 个航点, 首点: ({p1[0]:.4f}, {p1[1]:.4f})")

    # 导航到首点
    nav = GoToGoal(max_speed=1.0, gait_id=10)
    try:
        nav.start()
        nav.go_to(*p1)
    finally:
        nav.motion.stop()
        nav.motion.quit()
        nav.tracker.stop()

    TROT_SPEED = 1.0
    TROT1_DUR = 2.35
    TROT2_DUR = 1.8
    TROT1_BACK = 1.65
    TROT2_BACK = 2.65
    CRAWL_DUR = 3
    CRAWL2_DUR = 4
    TROT3_DUR = 0
    TROT4_DUR = 0.5

    # yaw=90° + 序列 1
    print("\n>>> 转向 yaw=90°...")
    turn_to(90)
    time.sleep(0.5)
    turn_cleanup(lie_down=False)
    time.sleep(0.5)

    ctrl1 = Robot_Ctrl()
    ctrl1.run()
    try:
        crawl_sequence(ctrl1, ctrl1.cmd_msg, "yaw=90°",
                       TROT1_DUR, CRAWL_DUR, TROT2_DUR,
                       TROT_SPEED, gait_id=10)
    finally:
        ctrl1.quit()
        time.sleep(0.5)

    # yaw=-90° + 序列 2
    print("\n>>> 转向 yaw=-90°...")
    turn_to(-90)
    time.sleep(0.5)
    turn_cleanup(lie_down=False)
    time.sleep(0.5)

    ctrl2 = Robot_Ctrl()
    ctrl2.run()
    try:
        crawl_sequence(ctrl2, ctrl2.cmd_msg, "yaw=-90°",
                       TROT1_BACK, CRAWL_DUR, TROT2_BACK,
                       TROT_SPEED, gait_id=10)
    finally:
        ctrl2.quit()
        time.sleep(0.5)

    # 导航剩余 pos4
    print("\n>>> 导航剩余 pos4 航点...")
    nav2 = GoToGoal(max_speed=1.0, gait_id=10)
    nav2.start()
    nav2.go_to_path(waypoints[1:])
    nav2.motion.stop()
    nav2.motion.quit()
    nav2.tracker.stop()

    # Phase 3-2: yaw=90° + 序列 2
    print("\n>>> 转向 yaw=90°...")
    turn_to(90)
    time.sleep(0.5)
    turn_cleanup(lie_down=False)
    time.sleep(0.5)

    ctrl3 = Robot_Ctrl()
    ctrl3.run()
    try:
        crawl_sequence(ctrl3, ctrl3.cmd_msg, "Phase3-2 yaw=90°",
                       TROT3_DUR, CRAWL2_DUR, TROT4_DUR,
                       TROT_SPEED, gait_id=10)
    finally:
        ctrl3.quit()
        time.sleep(0.5)

    # yaw=-90° + 序列 2
    print("\n>>> 转向 yaw=-90°...")
    turn_to(-90)
    time.sleep(0.5)
    turn_cleanup(lie_down=False)
    time.sleep(0.5)

    ctrl4 = Robot_Ctrl()
    ctrl4.run()
    try:
        crawl_sequence(ctrl4, ctrl4.cmd_msg, "Phase3-2 yaw=-90°",
                       TROT4_DUR, CRAWL2_DUR, TROT3_DUR,
                       TROT_SPEED, gait_id=10)
    finally:
        ctrl4.quit()

    # 导航额外点
    print("\n>>> 导航至 (2.02476, 7.23043) → (3.10791, 7.21444)")
    nav3 = GoToGoal(max_speed=1.0, gait_id=10)
    nav3.start()
    nav3.go_to(2.02476, 7.23043)
    nav3.go_to(3.10791, 7.21444)
    nav3.motion.stop()
    nav3.motion.quit()
    nav3.tracker.stop()

    print(">>> Phase 3 完成")


# ============================================================
# Phase 4: 独木桥导航 pos5 (内联, 使用共享 MotionLib)
# ============================================================

BRIDGE_MAX_SPEED = 0.12
BRIDGE_SPEED_MIN = 0.08
BRIDGE_MAX_YAW = 0.50
GAIT_BRIDGE = GaitId.TROT_SLOW
BRIDGE_BASE_VY = 0.05
BRIDGE_HEIGHT = 0.22
BRIDGE_PITCH = -0.08
BRIDGE_STEP_H = 0.05
BRIDGE_DISTANCE_TOL = 0.50
BRIDGE_TURN_SPD = 0.5
BRIDGE_MIN_VX = 0.05

FLAT_MAX_SPEED = 0.6
FLAT_MAX_YAW_RATE = 1.5
GAIT_NORMAL = GaitId.TROT_FAST
FLAT_DISTANCE_TOL = 0.05
FLAT_TURN_RATE = 0.8

IMU_ROLL_THRESHOLD = 0.03
VY_IMU_KP = 0.3
VY_IMU_MAX = 0.08
KP_CROSS_TRACK = 0.6
CROSS_TRACK_MAX_VY = 0.10
CROSS_TRACK_DEADZONE = 0.015
CROSS_TRACK_MAX_SKEW = 0.17

HEADING_THRESHOLD_P4 = 0.52
KP_HEADING_P4 = 2.0
KP_DISTANCE_P4 = 1.0


def point_to_segment_dist(px, py, ax, ay, bx, by):
    dx = bx - ax
    dy = by - ay
    if abs(dx) < 1e-6 and abs(dy) < 1e-6:
        return 0.0
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    proj_x = ax + t * dx
    proj_y = ay + t * dy
    sign = 1.0 if (px - proj_x) * (-dy) + (py - proj_y) * dx > 0 else -1.0
    return sign * math.sqrt((px - proj_x) ** 2 + (py - proj_y) ** 2)


def phase_4_bridge(sensor_node):
    print("\n" + "=" * 60)
    print("  Phase 4: 独木桥导航 (pos5)")
    print("=" * 60)

    global _shared_wz_sign

    pos_file = os.path.join(CODE_ROOT, 'lyy', 'pos5.txt')
    waypoints = load_waypoints(pos_file)
    print(f"加载 {len(waypoints)} 个航点")

    _start_shared()
    _calibrate_shared(gait_id=GAIT_NORMAL)

    for i, (wx, wy) in enumerate(waypoints):
        on_bridge = 1 <= i <= 6
        dist_tol = BRIDGE_DISTANCE_TOL if on_bridge else FLAT_DISTANCE_TOL
        print(f"\n>>> [{i+1}/{len(waypoints)}] → ({wx:.2f}, {wy:.2f}) {'[桥面]' if on_bridge else '[平地]'}")

        while rclpy.ok():
            rclpy.spin_once(sensor_node, timeout_sec=0.05)

            x, y, yaw = _read_gt()
            dx = wx - x
            dy = wy - y
            distance = math.sqrt(dx * dx + dy * dy)

            if distance < dist_tol:
                _shared_motion.stop()
                print(f"  ✓ 到达 dist={distance:.3f}m")
                break

            if on_bridge:
                max_spd = BRIDGE_MAX_SPEED
                max_wz = BRIDGE_MAX_YAW
                gait = GAIT_BRIDGE
                ht = BRIDGE_HEIGHT
                pitch = BRIDGE_PITCH
                sh = BRIDGE_STEP_H
                turn_spd = BRIDGE_TURN_SPD
            else:
                max_spd = FLAT_MAX_SPEED
                max_wz = FLAT_MAX_YAW_RATE
                gait = GAIT_NORMAL
                ht = 0.25
                pitch = -0.04
                sh = 0.06
                turn_spd = FLAT_TURN_RATE

            target_angle = math.atan2(dy, dx)
            heading_error = normalize_angle(target_angle - yaw)
            raw_diff = target_angle - yaw

            if abs(heading_error) > HEADING_THRESHOLD_P4:
                if abs(raw_diff) > math.pi:
                    turn_dir = -1 if raw_diff > 0 else 1
                else:
                    turn_dir = 1 if raw_diff > 0 else -1
                vx = 0.0 if not on_bridge else BRIDGE_MIN_VX
                wz = _shared_wz_sign * turn_spd * turn_dir
            else:
                vx = min(KP_DISTANCE_P4 * distance, max_spd)
                wz = _shared_wz_sign * KP_HEADING_P4 * heading_error
                wz = max(-max_wz, min(max_wz, wz))

            vy = 0.0
            if 1 <= i <= 4:
                vy = BRIDGE_BASE_VY
                roll = sensor_node.imu_roll
                if abs(roll) > IMU_ROLL_THRESHOLD:
                    vy += VY_IMU_KP * roll
                if abs(heading_error) < CROSS_TRACK_MAX_SKEW:
                    if i > 0:
                        ax, ay = waypoints[i - 1]
                        bx, by = waypoints[i]
                    else:
                        ax, ay = (0, 0)
                        bx, by = waypoints[0]
                    err_m = point_to_segment_dist(x, y, ax, ay, bx, by)
                    if abs(err_m) > CROSS_TRACK_DEADZONE:
                        vy_ct = -KP_CROSS_TRACK * err_m
                        vy += max(-CROSS_TRACK_MAX_VY, min(CROSS_TRACK_MAX_VY, vy_ct))
                vy = max(-CROSS_TRACK_MAX_VY, min(CROSS_TRACK_MAX_VY + BRIDGE_BASE_VY + VY_IMU_MAX, vy))

            _shared_motion.move(gait, vx=vx, vy=vy, wz=wz,
                                height=ht, step_h=sh, rpy=[0.0, pitch, 0.0])

            roll_d = math.degrees(sensor_node.imu_roll)
            print(f"  ({x:+.2f},{y:+.2f}) yaw={math.degrees(yaw):+.1f}° "
                  f"dist={distance:.2f}m vx={vx:.2f} vy={vy:+.3f} roll={roll_d:+.1f}°")

    _shared_motion.stop()
    print(">>> Phase 4 完成")


# ============================================================
# Phase 5: nav_path6 — 导航 pos6 + 跳跃 (使用共享 MotionLib)
# ============================================================

def phase_5_nav_path6():
    print("\n" + "=" * 60)
    print("  Phase 5: nav_path6 (pos6 + 跳跃)")
    print("=" * 60)

    pos_file = os.path.join(CODE_ROOT, 'wyx', 'pos6.txt')
    waypoints = load_waypoints(pos_file)
    print(f"加载 {len(waypoints)} 个航点")

    _start_shared()
    _calibrate_shared(gait_id=10)

    print(f">>> 导航至首点 ({waypoints[0][0]:.4f}, {waypoints[0][1]:.4f})")
    navigate_to(*waypoints[0], max_speed=1.6, gait_id=10)

    print("\n>>> 转向 yaw=-90°...")
    turn_to_heading(-90)

    print("\n>>> 前跳...")
    _shared_motion.jump_forward()

    print("\n>>> 导航剩余航点...")
    navigate_path(waypoints[1:], max_speed=1.0, gait_id=10)

    print("\n>>> 转向 yaw=0°...")
    turn_to_heading(0)

    _shared_motion.stop()
    print(">>> Phase 5 完成")


# ============================================================
# 主控
# ============================================================

def main():
    print("=" * 60)
    print("  全赛段自动编排器 (单进程, LCM 不断线)")
    print("  顺序: nav_path → 鱼眼循迹 → nav_path4 → 独木桥 → nav_path6")
    print("=" * 60)

    rclpy.init()
    sensor_node = SensorNode()

    try:
        # Phase 1: nav_path (共享 MotionLib)
        phase_1_nav_path()

        # Phase 2: 双鱼眼循迹 (共享 MotionLib)
        phase_2_fisheye(sensor_node)

        # Phase 2→3: 释放共享 LCM, 交给 Phase 3 独立管理
        _quit_shared()

        # Phase 3: nav_path4 (独立 LCM)
        phase_3_nav_path4()

        # Phase 3→4: Phase 3 已 quit 所有 LCM, 重新创建共享 MotionLib 供 Phase 4 使用
        global _shared_motion, _shared_tracker, _shared_wz_sign, _shared_started
        _shared_motion = MotionLib()
        _shared_tracker = GroundTruthTracker()
        _shared_wz_sign = None
        _shared_started = False

        # Phase 4: 独木桥 (共享 MotionLib)
        phase_4_bridge(sensor_node)

        # Phase 5: nav_path6 (共享 MotionLib, 不断线)
        phase_5_nav_path6()

    except KeyboardInterrupt:
        print("\n用户中断")
    finally:
        # 确保清理
        _quit_shared()
        sensor_node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()

    print("\n" + "=" * 60)
    print("  全赛段完成!")
    print("=" * 60)


if __name__ == '__main__':
    main()
