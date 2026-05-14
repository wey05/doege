#!/usr/bin/env python3
"""
doge_step5_modify.py - 航点导航 + 横线误差修正 + 斜坡后腿防滑

改进 (相比原 nav_path5.py):
  1. 横线误差修正: 实时计算偏离中线的距离，自动横移归中(解决踩黄线)
  2. 后腿防滑: 斜坡段降身体+前倾+横移补偿
  3. IMU roll 自适应 vy

pos5.txt 航点定义独木桥中线，机器狗走完即可通过赛道。
"""

import os
import sys
import time
import math

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(CURRENT_DIR)
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import numpy as np

from motion_list import MotionLib, GaitId

# ============================================================
# 可调参数
# ============================================================
# 平地导航
MAX_SPEED = 0.6
MAX_YAW_RATE = 1.5
KP_HEADING = 2.0
KP_DISTANCE = 1.0
DISTANCE_TOL = 0.05
HEADING_THRESHOLD = 0.52
TURN_RATE = 0.8
CONTROL_PERIOD = 0.05
GAIT_NORMAL = GaitId.TROT_FAST

# 桥面导航 (与 doge_step5.py ON_BRIDGE 阶段一致)
BRIDGE_MAX_SPEED = 0.12          # 桥面基础速度 (同 doge_step5: bridge_speed=0.12)
BRIDGE_SPEED_MIN = 0.08          # 最低限速
BRIDGE_SPEED_MAX = 0.16          # 最高限速
BRIDGE_MAX_YAW = 0.50
GAIT_BRIDGE = GaitId.TROT_SLOW   # 桥面步态 (同 doge_step5: gait_id=27)

# 桥面右倾抗滑 (左高20cm/右高10cm → 向右滑 → 需左移 vy>0)
BRIDGE_BASE_VY = 0.05            # 全程左移 (同 doge_step5: bridge_vy_comp=0.03)
BRIDGE_HEIGHT = 0.22             # 桥面身高 (同 doge_step5: pos_des[2]=0.22)
BRIDGE_PITCH = -0.08             # 桥面俯仰 (同 doge_step5: rpy[1]=-0.08)
BRIDGE_STEP_H = 0.05             # 桥面抬腿 (同 doge_step5: step_h=(0.05,0.05))
BRIDGE_DISTANCE_TOL = 0.50
BRIDGE_TURN_SPD = 0.5
BRIDGE_MIN_VX = 0.05

# IMU 额外补偿 (roll>0=右倾 → 叠加左移)
IMU_ROLL_THRESHOLD = 0.03
VY_IMU_KP = 0.3                     # IMU roll → 额外 vy
VY_IMU_MAX = 0.08

# 横线误差修正 (防止踩黄线)
KP_CROSS_TRACK = 0.6
CROSS_TRACK_MAX_VY = 0.10
CROSS_TRACK_DEADZONE = 0.015
CROSS_TRACK_MAX_SKEW = 0.17       # 身体歪斜>10°时不修正(越修越歪)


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


def point_to_segment_dist(px, py, ax, ay, bx, by):
    """计算点(px,py)到线段(ax,ay)-(bx,by)的垂直距离(带符号)"""
    dx = bx - ax
    dy = by - ay
    if abs(dx) < 1e-6 and abs(dy) < 1e-6:
        return 0.0
    # 投影参数 t ∈ [0,1]
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    proj_x = ax + t * dx
    proj_y = ay + t * dy
    # 有符号距离: 线段方向(dx,dy)逆时针90° = (-dy,dx), 即左侧为正
    sign = 1.0 if (px - proj_x) * (-dy) + (py - proj_y) * dx > 0 else -1.0
    return sign * math.sqrt((px - proj_x) ** 2 + (py - proj_y) ** 2)


class WaypointNavWithIMU(Node):
    """带 IMU 斜坡补偿 + 中线修正的航点导航器"""

    def __init__(self, waypoints):
        super().__init__('waypoint_nav_v2')
        self.waypoints = waypoints

        self.motion = MotionLib()
        self.tracker = None

        self.imu_roll = 0.0
        self._imu_sub = self.create_subscription(
            Imu, '/imu', self._imu_callback,
            rclpy.qos.QoSProfile(depth=1, reliability=rclpy.qos.QoSReliabilityPolicy.BEST_EFFORT)
        )
        self.get_logger().info("已订阅 /imu")

        self.wz_sign = None
        self.on_slope = False

    def _imu_callback(self, msg):
        q = msg.orientation
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        self.imu_roll = math.atan2(sinr_cosp, cosr_cosp)

    def start(self):
        sys.path.insert(0, os.path.join(CURRENT_DIR, '..', 'wyx'))
        from ground_truth_utils import GroundTruthTracker
        self.tracker = GroundTruthTracker()
        self.tracker.start()
        time.sleep(0.5)
        self.motion.stand_up()
        time.sleep(0.5)
        self._calibrate_wz_sign()

    def stop(self):
        self.motion.stop()
        try:
            self.motion.lie_down()
        except Exception:
            pass
        self.motion.quit()
        if self.tracker:
            self.tracker.stop()

    def _calibrate_wz_sign(self):
        _, _, yaw_before = self._read_state()
        self.motion.move(GAIT_NORMAL, vx=0.0, wz=0.3)
        time.sleep(0.6)
        self.motion.move(GAIT_NORMAL, vx=0.0, wz=0.0)
        time.sleep(0.4)
        _, _, yaw_after = self._read_state()
        yaw_diff = normalize_angle(yaw_after - yaw_before)
        self.wz_sign = 1 if yaw_diff > 0 else -1
        self.get_logger().info(
            f"转向标定: wz>0 → yaw {'增加' if self.wz_sign > 0 else '减少'}")

    def _read_state(self):
        x, y = self.tracker.get_position_xy()
        yaw = self.tracker.get_yaw()
        return x, y, yaw

    def _compute_bridge_vy(self, x, y, wp_idx, heading_error):
        """桥面横移速度 = 基础左移 + IMU补偿 + 中线归中(仅在对齐时)"""
        vy = BRIDGE_BASE_VY

        roll = self.imu_roll
        if abs(roll) > IMU_ROLL_THRESHOLD:
            vy += VY_IMU_KP * roll

        # 中线修正: 身体歪斜时跳过, 防止越修越歪
        if abs(heading_error) < CROSS_TRACK_MAX_SKEW:
            vy_ct = self._compute_cross_track_vy(x, y, wp_idx)
            vy += vy_ct

        return max(-CROSS_TRACK_MAX_VY, min(CROSS_TRACK_MAX_VY + BRIDGE_BASE_VY + VY_IMU_MAX, vy))

    def _compute_cross_track_vy(self, x, y, wp_idx):
        """计算横线误差 → 返回修正 vy(正=左移, 负=右移)"""
        if wp_idx >= len(self.waypoints):
            return 0.0
        if wp_idx > 0:
            ax, ay = self.waypoints[wp_idx - 1]
            bx, by = self.waypoints[wp_idx]
        else:
            ax, ay = (0, 0)
            bx, by = self.waypoints[0]
        err_m = point_to_segment_dist(x, y, ax, ay, bx, by)
        if abs(err_m) < CROSS_TRACK_DEADZONE:
            return 0.0
        vy = -KP_CROSS_TRACK * err_m   # err>0偏左→右移(vy<0)
        return max(-CROSS_TRACK_MAX_VY, min(CROSS_TRACK_MAX_VY, vy))

    def go_to(self, target_x, target_y, wp_idx=0, verbose=True):
        """运动到目标坐标。

        wp_idx=0: 平地接近, 不用修正
        wp_idx=1~3: 桥面倾斜段, 低抬腿+左移抗滑+提前切弯(不等走到航点)
        wp_idx=4: 出桥平路
        """
        on_bridge = 1 <= wp_idx <= 6
        dist_tol = BRIDGE_DISTANCE_TOL if on_bridge else DISTANCE_TOL

        if verbose:
            self.get_logger().info(
                f"→ ({target_x:.2f}, {target_y:.2f}) "
                f"{'[桥面]' if on_bridge else '[平地]'}")

        while rclpy.ok():
            x, y, yaw = self._read_state()
            dx = target_x - x
            dy = target_y - y
            distance = math.sqrt(dx * dx + dy * dy)

            if distance < dist_tol:
                self.motion.stop()
                if verbose:
                    self.get_logger().info(f"  ✓ 到达 距离={distance:.3f}m")
                return True

            # 桥面参数 vs 平地参数
            if on_bridge:
                max_spd = BRIDGE_MAX_SPEED
                max_wz = BRIDGE_MAX_YAW
                gait = GAIT_BRIDGE
                ht = BRIDGE_HEIGHT
                pitch = BRIDGE_PITCH
                sh = BRIDGE_STEP_H
                roll_cmd = 0.0
                turn_spd = BRIDGE_TURN_SPD
            else:
                max_spd = MAX_SPEED
                max_wz = MAX_YAW_RATE
                gait = GAIT_NORMAL
                ht = 0.25
                pitch = -0.04
                sh = 0.06
                roll_cmd = 0.0
                turn_spd = TURN_RATE

            # 航向控制
            target_angle = math.atan2(dy, dx)
            heading_error = normalize_angle(target_angle - yaw)
            raw_diff = target_angle - yaw

            if abs(heading_error) > HEADING_THRESHOLD:
                if abs(raw_diff) > math.pi:
                    turn_dir = -1 if raw_diff > 0 else 1
                else:
                    turn_dir = 1 if raw_diff > 0 else -1
                vx = 0.0 if not on_bridge else BRIDGE_MIN_VX  # 桥面不停, 慢速弧线转弯
                wz = self.wz_sign * turn_spd * turn_dir
            else:
                vx = min(KP_DISTANCE * distance, max_spd)
                wz = self.wz_sign * KP_HEADING * heading_error
                wz = max(-max_wz, min(max_wz, wz))

            # 横移: 平地=0, 桥面1→3=抗滑, 4→6=不加
            if 1 <= wp_idx <=4 :
                vy = self._compute_bridge_vy(x, y, wp_idx, heading_error)
            else:
                vy = 0.0

            self.motion.move(gait, vx=vx, vy=vy, wz=wz,
                             height=ht, step_h=sh,
                             rpy=(roll_cmd, pitch, 0.0))

            if verbose:
                roll_d = math.degrees(self.imu_roll)
                self.get_logger().info(
                    f"  ({x:+.2f},{y:+.2f}) yaw={math.degrees(yaw):+.1f}° "
                    f"dist={distance:.2f}m vx={vx:.2f} vy={vy:+.3f} "
                    f"roll={roll_d:+.1f}°"
                    f"{' [桥面]' if on_bridge else ' [平地]'}")

            rclpy.spin_once(self, timeout_sec=CONTROL_PERIOD)


def main():
    rclpy.init()

    pos_file = os.path.join(CURRENT_DIR, 'pos5.txt')
    waypoints = load_waypoints(pos_file)

    nav = WaypointNavWithIMU(waypoints)
    nav.get_logger().info(f"加载 {len(waypoints)} 个航点")

    try:
        nav.start()
        for i, (wx, wy) in enumerate(waypoints):
            nav.get_logger().info(f"\n>>> [{i+1}/{len(waypoints)}] ({wx:.4f}, {wy:.4f})")
            nav.go_to(wx, wy, wp_idx=i)

        nav.get_logger().info("\n=== 独木桥通过 ===")

    except KeyboardInterrupt:
        nav.get_logger().info("\n中断")
    finally:
        nav.stop()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
