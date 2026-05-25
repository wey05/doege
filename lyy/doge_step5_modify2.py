#!/usr/bin/env python3
"""
doge_step5_modify2.py - 桥面身体平行中线 + yaw对齐后vy归中

与 modify 版差异:
  1. 目标朝向从"指航点"改为"平行桥面线段"
  2. body歪时靠 wz 掰正, vy 只在身体对正后才生效
  3. 航点已调为精确90°倍数(180/90/0/270), 与桥面各段完全平行

pos5.txt 航点方向:
  航点1→2: 180° (西)     桥面倾斜段
  航点2→3:  90° (北)     桥面倾斜段
  航点3→4:   0° (东)     桥面倾斜段
  航点4→5→6: 270° (南)   出口段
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

# 桥面导航
BRIDGE_MAX_SPEED = 0.12
BRIDGE_MAX_YAW = 0.50
GAIT_BRIDGE = GaitId.TROT_SLOW

# 桥面抗滑
BRIDGE_BASE_VY = 0.03
BRIDGE_HEIGHT = 0.22
BRIDGE_PITCH = -0.08
BRIDGE_STEP_H = 0.05
BRIDGE_DISTANCE_TOL = 0.20       # 桥面到达容差(收窄防提前切弯)
CORNER_DISTANCE_TOL = 0.15       # 转角航点(0.10太紧→走过头)

# IMU补偿
IMU_ROLL_THRESHOLD = 0.03
VY_IMU_KP = 0.3
VY_IMU_MAX = 0.08

# 横线修正(身体对正时才启用)
KP_CROSS_TRACK = 0.6
CROSS_TRACK_MAX_VY = 0.10
CROSS_TRACK_DEADZONE = 0.015
CROSS_TRACK_MAX_SKEW = 0.17       # yaw偏差>10°时不修正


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
    """点到线段的有符号垂直距离, 正值=在线左侧"""
    dx = bx - ax
    dy = by - ay
    if abs(dx) < 1e-6 and abs(dy) < 1e-6:
        return 0.0
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    proj_x = ax + t * dx
    proj_y = ay + t * dy
    sign = 1.0 if (px - proj_x) * (-dy) + (py - proj_y) * dx > 0 else -1.0
    return sign * math.sqrt((px - proj_x) ** 2 + (py - proj_y) ** 2)


class WaypointNavV2(Node):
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

        self.wz_sign = None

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
        self.get_logger().info(f"转向标定: wz>0 → yaw {'增加' if self.wz_sign>0 else '减少'}")

    def _read_state(self):
        x, y = self.tracker.get_position_xy()
        yaw = self.tracker.get_yaw()
        return x, y, yaw

    def _path_heading(self, wp_idx):
        """计算桥面线段方向(身体应该保持的朝向)"""
        if wp_idx < 1 or wp_idx >= len(self.waypoints):
            return None
        ax, ay = self.waypoints[wp_idx - 1]
        bx, by = self.waypoints[wp_idx]
        return math.atan2(by - ay, bx - ax)

    def _cross_track_vy(self, x, y, wp_idx):
        if wp_idx < 1 or wp_idx >= len(self.waypoints):
            return 0.0
        ax, ay = self.waypoints[wp_idx - 1]
        bx, by = self.waypoints[wp_idx]
        err = point_to_segment_dist(x, y, ax, ay, bx, by)
        if abs(err) < CROSS_TRACK_DEADZONE:
            return 0.0
        vy = -KP_CROSS_TRACK * err
        return max(-CROSS_TRACK_MAX_VY, min(CROSS_TRACK_MAX_VY, vy))

    def go_to(self, target_x, target_y, wp_idx=0, verbose=True):
        on_bridge = 1 <= wp_idx <= 4
        # 转角航点(1,2,3)用更窄容差，确保走到拐角才转
        if wp_idx in (1, 2, 3):
            dist_tol = CORNER_DISTANCE_TOL
        elif on_bridge:
            dist_tol = BRIDGE_DISTANCE_TOL
        else:
            dist_tol = DISTANCE_TOL
        path_hdg = self._path_heading(wp_idx) if on_bridge else None

        bridge_stages = "桥面" if on_bridge else "平地"
        if path_hdg is not None:
            bridge_stages += f" path={math.degrees(path_hdg):.0f}°"

        if verbose:
            self.get_logger().info(f"→ ({target_x:.2f}, {target_y:.2f}) [{bridge_stages}]")

        while rclpy.ok():
            x, y, yaw = self._read_state()
            dx = target_x - x
            dy = target_y - y
            distance = math.sqrt(dx * dx + dy * dy)

            if distance < dist_tol:
                self.motion.stop()
                if verbose:
                    self.get_logger().info(f"  ✓ 到达 dist={distance:.3f}m")
                return True

            # 参数
            if on_bridge:
                max_spd = BRIDGE_MAX_SPEED
                max_wz = BRIDGE_MAX_YAW
                gait = GAIT_BRIDGE
                ht = BRIDGE_HEIGHT
                pitch = BRIDGE_PITCH
                sh = BRIDGE_STEP_H
            else:
                max_spd = MAX_SPEED
                max_wz = MAX_YAW_RATE
                gait = GAIT_NORMAL
                ht = 0.25
                pitch = -0.04
                sh = 0.06

            # ---- 朝向控制 ----
            if on_bridge and path_hdg is not None:
                # 桥面: 目标朝向 = 桥面方向(身体平行桥中线)
                target_heading = path_hdg
            else:
                # 平地: 目标朝向 = 指向航点
                target_heading = math.atan2(dy, dx)

            heading_error = normalize_angle(target_heading - yaw)
            raw_diff = target_heading - yaw

            if abs(heading_error) > HEADING_THRESHOLD:
                if abs(raw_diff) > math.pi:
                    turn_dir = -1 if raw_diff > 0 else 1
                else:
                    turn_dir = 1 if raw_diff > 0 else -1
                vx = 0.0 if not on_bridge else max_spd * 0.3
                wz = self.wz_sign * TURN_RATE * turn_dir
                wz = max(-max_wz, min(max_wz, wz * 0.5 if on_bridge else wz))
            else:
                vx = min(KP_DISTANCE * distance, max_spd)
                wz = self.wz_sign * KP_HEADING * heading_error
                wz = max(-max_wz, min(max_wz, wz))

            # ---- 横移(倾斜段1→3, 出口4不加) ----
            if on_bridge and wp_idx <= 3:
                vy = BRIDGE_BASE_VY

                # IMU补偿
                roll = self.imu_roll
                if abs(roll) > IMU_ROLL_THRESHOLD:
                    vy += VY_IMU_KP * roll

                # 中线修正: 只在身体对齐时启用
                if abs(heading_error) < CROSS_TRACK_MAX_SKEW:
                    vy += self._cross_track_vy(x, y, wp_idx)
            else:
                vy = 0.0

            self.motion.move(gait, vx=vx, vy=vy, wz=wz,
                             height=ht, step_h=sh,
                             rpy=(0.0, pitch, 0.0))

            if verbose:
                roll_d = math.degrees(self.imu_roll)
                self.get_logger().info(
                    f"  ({x:+.2f},{y:+.2f}) yaw={math.degrees(yaw):+.0f}° "
                    f"tgt={math.degrees(target_heading):+.0f}° err={math.degrees(heading_error):+.0f}° "
                    f"dist={distance:.2f}m vx={vx:.2f} vy={vy:+.3f}"
                    f"{' [桥面]' if on_bridge else ''}")


def main():
    rclpy.init()

    pos_file = os.path.join(CURRENT_DIR, 'pos5_2.txt')
    waypoints = load_waypoints(pos_file)

    nav = WaypointNavV2(waypoints)
    nav.get_logger().info(f"加载 {len(waypoints)} 个航点:")
    for i, (x, y) in enumerate(waypoints):
        hdg = ""
        if i > 0:
            h = math.degrees(math.atan2(y - waypoints[i-1][1], x - waypoints[i-1][0]))
            hdg = f" → {h:.0f}°"
        nav.get_logger().info(f"  [{i}] ({x:.4f}, {y:.4f}){hdg}")

    try:
        nav.start()
        for i, (wx, wy) in enumerate(waypoints):
            nav.get_logger().info(f"\n>>> [{i+1}/{len(waypoints)}]")
            nav.go_to(wx, wy, wp_idx=i)

        nav.get_logger().info("\n>>> 到达终点, 右移5cm")
        t0 = time.time()
        while time.time() - t0 < 0.45:
            nav.motion.move(GaitId.TROT_SLOW, vx=0.0, vy=-0.12, wz=0.0)
            time.sleep(0.05)
        nav.motion.stop()

        nav.get_logger().info("\n=== 完成 ===")

    except KeyboardInterrupt:
        nav.get_logger().info("\n中断")
    finally:
        nav.stop()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
