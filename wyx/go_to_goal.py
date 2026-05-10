#!/usr/bin/env python3
"""
go_to_goal.py - 基于 Ground Truth 的航点导航算法
通过实时获取位置和朝向，控制机器狗运动到指定坐标

使用方式:
    from go_to_goal import GoToGoal

    nav = GoToGoal()
    nav.start()
    nav.go_to(1.0, 0.5)
    nav.go_to(1.0, 1.0)
    nav.stop()

或直接调用函数:
    from go_to_goal import go_to_goal
    go_to_goal(target_x=1.0, target_y=0.5)
"""
import sys
import os
import time
import math

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from wyx.ground_truth_utils import GroundTruthTracker
from motion_list import MotionLib


def normalize_angle(angle):
    """将角度归一化到 [-pi, pi]"""
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle


class GoToGoal(object):
    """
    航点导航控制器

    算法:
        1. 从四元数获取稳定连续的 yaw (范围 [-pi, pi])
        2. 启动时自动标定 wz 实际转向方向
        3. 大角度偏差: 固定速率原地转向，锁定方向防振荡
        4. 小角度偏差: P 控制边走边修正

    Args:
        max_speed: 最大前进速度 m/s
        max_yaw_rate: 最大转向角速度 rad/s
        kp_heading: 航向比例增益
        kp_distance: 距离比例增益
        distance_tol: 到达容差 m
        heading_threshold: 大角度/小角度分界阈值 rad (默认 30°)
        turn_rate: 原地转向角速度 rad/s
        control_period: 控制周期 s
        gait_id: 步态 ID
    """

    def __init__(self, max_speed=0.6, max_yaw_rate=1.5,
                 kp_heading=2.0, kp_distance=1.0,
                 distance_tol=0.02, heading_threshold=0.52,
                 turn_rate=0.8, control_period=0.05,
                 gait_id=10):
        self.max_speed = max_speed
        self.max_yaw_rate = max_yaw_rate
        self.kp_heading = kp_heading
        self.kp_distance = kp_distance
        self.distance_tol = distance_tol
        self.heading_threshold = heading_threshold
        self.turn_rate = turn_rate
        self.control_period = control_period
        self.gait_id = gait_id

        self.tracker = GroundTruthTracker()
        self.motion = MotionLib()
        self.started = False
        self.wz_sign = None

    def start(self):
        """启动导航器（启动追踪 + 站立 + 标定转向方向）"""
        if self.started:
            return
        self.tracker.start()
        time.sleep(0.5)
        self.motion.stand_up()
        time.sleep(0.5)
        self._calibrate_wz_sign()
        self.started = True

    def stop(self):
        """停止导航器"""
        if self.started:
            self.motion.stop()
            self.motion.lie_down()
            self.motion.quit()
            self.tracker.stop()
            self.started = False

    def _calibrate_wz_sign(self):
        """自动标定: wz > 0 时 yaw 增加 (+1) 还是减少 (-1)

        发送正 wz 测试转向，根据 yaw 变化判定方向。
        yaw 从四元数计算，范围 [-pi, pi] 无跳变。
        """
        _, _, yaw_before = self._read_state()
        self.motion.move(self.gait_id, vx=0.0, wz=0.3)
        time.sleep(0.6)
        self.motion.move(self.gait_id, vx=0.0, wz=0.0)
        time.sleep(0.4)
        _, _, yaw_after = self._read_state()

        yaw_diff = normalize_angle(yaw_after - yaw_before)
        self.wz_sign = 1 if yaw_diff > 0 else -1
        print(f">>> 转向标定: wz>0 使 yaw {'增加' if self.wz_sign > 0 else '减少'} (sign={self.wz_sign})")

    def _read_state(self):
        """读取位置和偏航角

        yaw 从四元数计算，范围 [-pi, pi]，无跳变。

        Returns:
            (x, y, yaw) yaw 为弧度
        """
        x, y = self.tracker.get_position_xy()
        yaw = self.tracker.get_yaw()
        return x, y, yaw

    def go_to(self, target_x, target_y, verbose=True):
        """运动到指定坐标

        Args:
            target_x: 目标 X 坐标 m
            target_y: 目标 Y 坐标 m
            verbose: 是否打印实时状态

        Returns:
            True: 到达目标
        """
        if not self.started:
            self.start()

        if verbose:
            print(f">>> 导航至目标: ({target_x:.2f}, {target_y:.2f})")

        while True:
            x, y, yaw = self._read_state()

            dx = target_x - x
            dy = target_y - y
            distance = math.sqrt(dx * dx + dy * dy)
            target_angle = math.atan2(dy, dx)

            if distance < self.distance_tol:
                self.motion.stop()
                if verbose:
                    print(f">>> 到达目标! ({x:.2f}, {y:.2f}), 距离: {distance:.3f}m")
                return True

            heading_error = normalize_angle(target_angle - yaw)
            raw_diff = target_angle - yaw

            if abs(heading_error) > self.heading_threshold:
                if abs(raw_diff) > math.pi:
                    turn_dir = -1 if raw_diff > 0 else 1
                else:
                    turn_dir = 1 if raw_diff > 0 else -1
                vx = 0.0
                wz = self.wz_sign * self.turn_rate * turn_dir
                wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))
            else:
                vx = min(self.kp_distance * distance, self.max_speed)
                wz = self.wz_sign * self.kp_heading * heading_error
                wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))

            self.motion.move(self.gait_id, vx=vx, wz=wz)

            if verbose:
                print(f"  ({x:+.2f},{y:+.2f}) yaw={math.degrees(yaw):+.1f}° "
                      f"tgt={math.degrees(target_angle):+.1f}° "
                      f"err={math.degrees(heading_error):+.1f}° "
                      f"dist={distance:.2f}m vx={vx:.2f} wz={wz:.2f}"
                      f"{' [转向中]' if abs(heading_error) > self.heading_threshold else ''}")

            time.sleep(self.control_period)

    def go_to_path(self, waypoints, verbose=True):
        """按路径点序列运动"""
        for i, (wx, wy) in enumerate(waypoints):
            if verbose:
                print(f"\n>>> 路径点 [{i+1}/{len(waypoints)}]")
            result = self.go_to(wx, wy, verbose)
            if not result:
                return False
        return True


_nav_instance = None


def _get_nav():
    global _nav_instance
    if _nav_instance is None:
        _nav_instance = GoToGoal()
    return _nav_instance


def go_to_goal(target_x, target_y, speed=0.6, verbose=True):
    """运动到指定坐标（便捷函数）"""
    nav = _get_nav()
    nav.max_speed = speed
    if not nav.started:
        nav.start()
    return nav.go_to(target_x, target_y, verbose)


def go_to_path(waypoints, speed=0.6, verbose=True):
    """按路径点序列运动（便捷函数）"""
    nav = _get_nav()
    nav.max_speed = speed
    if not nav.started:
        nav.start()
    return nav.go_to_path(waypoints, verbose)


def cleanup():
    """清理导航器"""
    global _nav_instance
    if _nav_instance is not None:
        _nav_instance.stop()
        _nav_instance = None


if __name__ == '__main__':
    nav = GoToGoal(max_speed=0.6, gait_id=10)

    try:
        nav.start()

        print("\n=== 演示: 运动到 (1.0, 0.0) ===")
        nav.go_to(1.0, 0.0)

        time.sleep(0.5)

        print("\n=== 演示: 运动到 (1.0, 1.0) ===")
        nav.go_to(1.0, 1.0)

        time.sleep(0.5)

        print("\n=== 演示: 路径点序列 ===")
        nav.go_to_path([
            (0.5, 0.0),
            (0.5, 0.5),
            (0.0, 0.0),
        ])

    except KeyboardInterrupt:
        print("\n中断")

    nav.stop()
    print("演示完成")