#!/usr/bin/env python3
"""
motion_truth.py - 基于 Ground Truth 的精确运动控制库
通过实时获取位置和朝向，实现精确的距离/角度移动

使用方式:
    from motion_truth import MotionTruth

    mt = MotionTruth()
    mt.start()
    mt.forward(2.0)        # 前进 2m
    mt.turn_left(90)        # 左转 90°
    mt.strafe_left(1.0)     # 左横移 1m
    mt.backward(0.5)        # 后退 0.5m
    mt.go_to(3.0, 4.0)     # 导航到 (3,4)
    mt.lie_down()
    mt.quit()

开启调试打印:
    mt.set_debug(True)      # 开启: 打印每步位置/偏差
    mt.set_debug(False)     # 关闭: 只打印开始/到达

模块级便捷函数:
    from motion_truth import forward, turn_left, go_to
    forward(2.0)
    turn_left(90)
    go_to(1.0, 2.0)
    cleanup()
"""
import sys
import os
import time
import math

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from wyx.ground_truth_utils import GroundTruthTracker
from motion_list import MotionLib, GaitId


def normalize_angle(angle):
    """将角度归一化到 [-pi, pi]"""
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle


class MotionTruth(object):
    """
    基于 Ground Truth 的精确运动控制库

    Args:
        speed: 默认移动速度 m/s
        max_speed: 最大移动速度 m/s
        max_yaw_rate: 最大转向角速度 rad/s
        distance_tol: 到达距离容差 m
        angle_tol: 到达角度容差 rad (默认 3°)
        heading_threshold: 大角度/小角度分界 rad (默认 30°)
        turn_rate: 原地转向速率 rad/s
        kp_heading: 航向比例增益
        kp_distance: 距离比例增益
        kp_turn: 转向比例增益
        slow_threshold: 转向减速阈值 rad (默认 15°)
        gait_id: 步态 ID
        control_period: 控制周期 s
        verbose: 是否打印开始/到达消息
        debug: 是否打印每步详细状态
    """

    def __init__(self, speed=0.6, max_speed=1.6, max_yaw_rate=1.5,
                 distance_tol=0.02, angle_tol=math.radians(0.01),
                 heading_threshold=math.radians(30), turn_rate=0.8,
                 kp_heading=2.0, kp_distance=1.0, kp_turn=3.0,
                 slow_threshold=math.radians(15),
                 gait_id=GaitId.TROT_FAST, control_period=0.05,
                 verbose=True, debug=False):
        self.speed = speed
        self.max_speed = max_speed
        self.max_yaw_rate = max_yaw_rate
        self.distance_tol = distance_tol
        self.angle_tol = angle_tol
        self.heading_threshold = heading_threshold
        self.turn_rate = turn_rate
        self.kp_heading = kp_heading
        self.kp_distance = kp_distance
        self.kp_turn = kp_turn
        self.slow_threshold = slow_threshold
        self.gait_id = gait_id
        self.control_period = control_period
        self.verbose = verbose
        self.debug = debug

        self.tracker = GroundTruthTracker()
        self.motion = MotionLib()
        self.started = False
        self.wz_sign = None

    def set_debug(self, enabled):
        """开启/关闭调试打印 (每步位置/偏差)"""
        self.debug = enabled

    def set_verbose(self, enabled):
        """开启/关闭摘要打印 (开始/到达消息)"""
        self.verbose = enabled

    # ----------------------------------------------------------
    # 生命周期
    # ----------------------------------------------------------

    def start(self):
        """启动 (追踪器 + 站立 + 标定转向方向)"""
        if self.started:
            return
        self.tracker.start()
        time.sleep(0.5)
        self.motion.stand_up()
        time.sleep(0.5)
        self._calibrate_wz_sign()
        self.started = True

    def stop(self):
        """停止 (趴下 + 清理)"""
        if self.started:
            self.motion.stop()
            self.motion.lie_down()
            self.motion.quit()
            self.tracker.stop()
            self.started = False

    def quit(self):
        """同 stop"""
        self.stop()

    def stand_up(self):
        """站立"""
        self.motion.stand_up()

    def lie_down(self):
        """趴下"""
        self.motion.lie_down()

    # ----------------------------------------------------------
    # 状态读取
    # ----------------------------------------------------------

    def get_position(self):
        """获取当前位置 [x, y, z]"""
        return self.tracker.get_position()

    def get_position_xy(self):
        """获取当前位置 (x, y)"""
        return self.tracker.get_position_xy()

    def get_yaw(self):
        """获取当前偏航角 (弧度)"""
        return self.tracker.get_yaw()

    def get_yaw_deg(self):
        """获取当前偏航角 (度)"""
        return self.tracker.get_yaw_deg()

    def _read_state(self):
        """读取完整状态 (x, y, yaw_rad)"""
        x, y = self.tracker.get_position_xy()
        yaw = self.tracker.get_yaw()
        return x, y, yaw

    # ----------------------------------------------------------
    # 标定
    # ----------------------------------------------------------

    def _calibrate_wz_sign(self):
        """自动标定: wz > 0 时 yaw 增加还是减少"""
        _, _, yaw_before = self._read_state()
        self.motion.move(self.gait_id, vx=0.0, wz=0.3)
        time.sleep(0.6)
        self.motion.move(self.gait_id, vx=0.0, wz=0.0)
        time.sleep(0.4)
        _, _, yaw_after = self._read_state()

        yaw_diff = normalize_angle(yaw_after - yaw_before)
        self.wz_sign = 1 if yaw_diff > 0 else -1
        if self.verbose:
            print(f"[标定] wz>0 使 yaw {'增加' if self.wz_sign > 0 else '减少'} (sign={self.wz_sign})")

    # ----------------------------------------------------------
    # 核心导航: go_to
    # ----------------------------------------------------------

    def go_to(self, target_x, target_y, speed=None):
        """导航到指定世界坐标"""
        if not self.started:
            self.start()
        if speed is not None:
            old_speed = self.speed
            self.speed = speed

        if self.verbose:
            print(f"[导航] 目标: ({target_x:.2f}, {target_y:.2f})")

        turn_direction = None

        while True:
            x, y, yaw = self._read_state()

            dx = target_x - x
            dy = target_y - y
            distance = math.sqrt(dx * dx + dy * dy)
            target_angle = math.atan2(dy, dx)

            if distance < self.distance_tol:
                self.motion.stop()
                if self.verbose:
                    print(f"[导航] 到达 ({x:.2f}, {y:.2f}), 误差: {distance:.3f}m")
                break

            heading_error = normalize_angle(target_angle - yaw)

            if abs(heading_error) > self.heading_threshold:
                if turn_direction is None:
                    turn_direction = 1 if heading_error > 0 else -1
                vx = 0.0
                wz = self.wz_sign * self.turn_rate * turn_direction
                wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))
            else:
                turn_direction = None
                vx = min(self.kp_distance * distance, self.speed)
                wz = self.wz_sign * self.kp_heading * heading_error
                wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))

            self.motion.move(self.gait_id, vx=vx, wz=wz)

            if self.debug:
                print(f"  ({x:+.2f},{y:+.2f}) yaw={math.degrees(yaw):+.1f}° "
                      f"err={math.degrees(heading_error):+.1f}° "
                      f"dist={distance:.2f}m vx={vx:.2f} wz={wz:.2f}"
                      f"{' [转向]' if turn_direction else ''}")

            time.sleep(self.control_period)

        if speed is not None:
            self.speed = old_speed

    def go_to_path(self, waypoints, speed=None):
        """按路径点序列导航"""
        for i, (wx, wy) in enumerate(waypoints):
            if self.verbose:
                print(f"[路径] 点 [{i+1}/{len(waypoints)}]")
            self.go_to(wx, wy, speed)

    # ----------------------------------------------------------
    # 核心导航: turn / turn_to
    # ----------------------------------------------------------

    def turn(self, angle_deg):
        """原地转向指定角度 (正=左转, 负=右转)"""
        if not self.started:
            self.start()

        angle_rad = math.radians(angle_deg)

        if abs(angle_rad) < self.angle_tol:
            if self.verbose:
                print(f"[转向] 角度过小 ({angle_deg:.1f}°), 跳过")
            return

        _, _, yaw_start = self._read_state()
        target_yaw = yaw_start + angle_rad

        if self.verbose:
            print(f"[转向] {angle_deg:+.1f}° (目标: {math.degrees(target_yaw):+.1f}°)")

        while True:
            _, _, yaw_current = self._read_state()
            remaining = normalize_angle(target_yaw - yaw_current)

            if abs(remaining) < self.angle_tol:
                self.motion.stop()
                if self.verbose:
                    actual = math.degrees(normalize_angle(yaw_current - yaw_start))
                    print(f"[转向] 完成, 实际 {actual:.1f}°, 误差 {math.degrees(remaining):.1f}°")
                return

            if abs(remaining) > self.slow_threshold:
                direction = 1 if remaining > 0 else -1
                wz = self.wz_sign * self.turn_rate * direction
                wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))
            else:
                wz = self.wz_sign * self.kp_turn * remaining
                wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))

            self.motion.move(self.gait_id, vx=0.0, wz=wz)

            if self.debug:
                print(f"  yaw={math.degrees(yaw_current):+.1f}° "
                      f"剩余={math.degrees(remaining):+.1f}° wz={wz:.2f}")

            time.sleep(self.control_period)

    def turn_to(self, target_yaw_deg):
        """转到绝对朝向"""
        if not self.started:
            self.start()

        target_yaw_rad = math.radians(target_yaw_deg)

        if self.verbose:
            print(f"[转向] 转到朝向 {target_yaw_deg:+.1f}°")

        while True:
            _, _, yaw_current = self._read_state()
            remaining = normalize_angle(target_yaw_rad - yaw_current)

            if abs(remaining) < self.angle_tol:
                self.motion.stop()
                if self.verbose:
                    print(f"[转向] 到达朝向 {math.degrees(yaw_current):+.1f}°, 误差 {math.degrees(remaining):.1f}°")
                return

            if abs(remaining) > self.slow_threshold:
                direction = 1 if remaining > 0 else -1
                wz = self.wz_sign * self.turn_rate * direction
                wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))
            else:
                wz = self.wz_sign * self.kp_turn * remaining
                wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))

            self.motion.move(self.gait_id, vx=0.0, wz=wz)

            if self.debug:
                print(f"  yaw={math.degrees(yaw_current):+.1f}° "
                      f"剩余={math.degrees(remaining):+.1f}° wz={wz:.2f}")

            time.sleep(self.control_period)

    # ----------------------------------------------------------
    # 方向移动: forward / backward / strafe
    # ----------------------------------------------------------

    def forward(self, distance, speed=None):
        """前进指定距离 (沿当前朝向), 完成后回正朝向"""
        if not self.started:
            self.start()
        _, _, yaw_before = self._read_state()
        x, y, yaw = self._read_state()
        target_x = x + distance * math.cos(yaw)
        target_y = y + distance * math.sin(yaw)
        self.go_to(target_x, target_y, speed)
        self.turn_to(math.degrees(yaw_before))

    def backward(self, distance, speed=None):
        """后退指定距离"""
        self.forward(-distance, speed)

    def strafe_left(self, distance, speed=None):
        """左横移指定距离, 完成后回正朝向"""
        if not self.started:
            self.start()
        _, _, yaw_before = self._read_state()
        x, y, yaw = self._read_state()
        target_x = x - distance * math.sin(yaw)
        target_y = y + distance * math.cos(yaw)
        self.go_to(target_x, target_y, speed)
        self.turn_to(math.degrees(yaw_before))

    def strafe_right(self, distance, speed=None):
        """右横移指定距离"""
        self.strafe_left(-distance, speed)

    # ----------------------------------------------------------
    # 组合运动: 转向后移动
    # ----------------------------------------------------------

    def forward_turn(self, distance, angle_deg, speed=None):
        """转向后前进: 先转 angle_deg°，再前进 distance"""
        self.turn(angle_deg)
        time.sleep(0.2)
        self.forward(distance, speed)

    def turn_left(self, angle_deg=90):
        """左转指定角度"""
        self.turn(abs(angle_deg))

    def turn_right(self, angle_deg=90):
        """右转指定角度"""
        self.turn(-abs(angle_deg))

    def turn_left_then_forward(self, angle_deg, distance, speed=None):
        """左转后前进"""
        self.turn_left(angle_deg)
        time.sleep(0.2)
        self.forward(distance, speed)

    def turn_right_then_forward(self, angle_deg, distance, speed=None):
        """右转后前进"""
        self.turn_right(angle_deg)
        time.sleep(0.2)
        self.forward(distance, speed)

    # ----------------------------------------------------------
    # 便捷方法
    # ----------------------------------------------------------

    def get_state(self):
        """获取完整状态 dict"""
        x, y, yaw = self._read_state()
        return {
            'x': x,
            'y': y,
            'yaw_rad': yaw,
            'yaw_deg': math.degrees(yaw),
        }

    def print_state(self):
        """打印当前状态"""
        x, y, yaw = self._read_state()
        print(f"位置: ({x:+.3f}, {y:+.3f}), 朝向: {math.degrees(yaw):+.1f}°")


_mt_instance = None


def _get_mt():
    global _mt_instance
    if _mt_instance is None:
        _mt_instance = MotionTruth()
    return _mt_instance


def start():
    _get_mt().start()


def stop():
    _get_mt().stop()


def set_debug(enabled):
    """开启/关闭调试打印"""
    _get_mt().set_debug(enabled)


def set_verbose(enabled):
    """开启/关闭摘要打印"""
    _get_mt().set_verbose(enabled)


def forward(distance, speed=None):
    """前进指定距离"""
    mt = _get_mt()
    if not mt.started:
        mt.start()
    mt.forward(distance, speed)


def backward(distance, speed=None):
    """后退指定距离"""
    mt = _get_mt()
    if not mt.started:
        mt.start()
    mt.backward(distance, speed)


def strafe_left(distance, speed=None):
    """左横移指定距离"""
    mt = _get_mt()
    if not mt.started:
        mt.start()
    mt.strafe_left(distance, speed)


def strafe_right(distance, speed=None):
    """右横移指定距离"""
    mt = _get_mt()
    if not mt.started:
        mt.start()
    mt.strafe_right(distance, speed)


def turn(angle_deg):
    """原地转向指定角度 (正=左转, 负=右转)"""
    mt = _get_mt()
    if not mt.started:
        mt.start()
    mt.turn(angle_deg)


def turn_left(angle_deg=90):
    """左转指定角度"""
    mt = _get_mt()
    if not mt.started:
        mt.start()
    mt.turn_left(angle_deg)


def turn_right(angle_deg=90):
    """右转指定角度"""
    mt = _get_mt()
    if not mt.started:
        mt.start()
    mt.turn_right(angle_deg)


def turn_to(target_yaw_deg):
    """转到绝对朝向 (度)"""
    mt = _get_mt()
    if not mt.started:
        mt.start()
    mt.turn_to(target_yaw_deg)


def go_to(target_x, target_y, speed=None):
    """导航到指定世界坐标"""
    mt = _get_mt()
    if not mt.started:
        mt.start()
    mt.go_to(target_x, target_y, speed)


def go_to_path(waypoints, speed=None):
    """按路径点序列导航"""
    mt = _get_mt()
    if not mt.started:
        mt.start()
    mt.go_to_path(waypoints, speed)


def stand_up():
    _get_mt().stand_up()


def lie_down():
    _get_mt().lie_down()


def print_state():
    _get_mt().print_state()


def cleanup():
    global _mt_instance
    if _mt_instance is not None:
        _mt_instance.stop()
        _mt_instance = None


if __name__ == '__main__':
    mt = MotionTruth()

    try:
        mt.start()

        print("\n=== 当前状态 ===")
        mt.print_state()

        print("\n=== 前进 1.0m ===")
        mt.forward(1.0)
        mt.print_state()

        print("\n=== 左转 90° ===")
        mt.turn_left(90)
        mt.print_state()

        print("\n=== 右横移 0.5m ===")
        mt.strafe_right(0.5)
        mt.print_state()

        print("\n=== 开启调试打印 ===")
        mt.set_debug(True)
        mt.forward(1.0)
        mt.set_debug(False)

        print("\n=== 导航到 (2.0, 2.0) ===")
        mt.go_to(2.0, 2.0)
        mt.print_state()

        print("\n=== 转到朝向 0° ===")
        mt.turn_to(0)
        mt.print_state()

    except KeyboardInterrupt:
        print("\n中断")

    mt.stop()
    print("演示完成")