#!/usr/bin/env python3
"""
turn_angle.py - 基于四元数偏航角的精确原地转向控制
通过实时获取偏航角，控制机器狗转向指定角度

使用方式:
    from turn_angle import TurnController

    ctrl = TurnController()
    ctrl.start()
    ctrl.turn(90)      # 右转 90°
    ctrl.turn(-45)     # 左转 45°
    ctrl.turn_to(180)  // 转到绝对朝向 180°
    ctrl.stop()

或直接调用函数:
    from turn_angle import turn, turn_to
    turn(90)           # 右转 90°
    turn_to(0)         # 转到朝向 0°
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


class TurnController(object):
    """
    原地转向控制器

    算法:
        1. 从四元数获取稳定连续的 yaw (范围 [-pi, pi])
        2. 启动时自动标定 wz 实际转向方向
        3. 大角度偏差: 固定速率转向
        4. 小角度偏差: P 控制减速逼近

    Args:
        max_yaw_rate: 最大转向角速度 rad/s
        kp: 比例增益 (接近目标时减速)
        angle_tol: 到达容差 rad (默认 0.1°)
        slow_threshold: 减速阈值 rad (默认 15°)
        control_period: 控制周期 s
        turn_rate: 大角度转向速率 rad/s
        gait_id: 步态 ID
    """

    def __init__(self, max_yaw_rate=1.5, kp=3.0,
                 angle_tol=math.radians(0.1), slow_threshold=math.radians(15),
                 control_period=0.05, turn_rate=0.8, gait_id=10):
        self.max_yaw_rate = max_yaw_rate
        self.kp = kp
        self.angle_tol = angle_tol
        self.slow_threshold = slow_threshold
        self.control_period = control_period
        self.turn_rate = turn_rate
        self.gait_id = gait_id

        self.tracker = GroundTruthTracker()
        self.motion = MotionLib()
        self.motion.msg.mode = 12
        self.motion.msg.life_count += 1
        self.motion.ctrl.Send_cmd(self.motion.msg)
        self.started = False
        self.wz_sign = None

    def start(self):
        """启动控制器（启动追踪 + 站立 + 标定转向方向）"""
        if self.started:
            return
        self.tracker.start()
        time.sleep(0.5)
        self.motion.stand_up()
        time.sleep(0.5)
        self._calibrate_wz_sign()
        self.started = True

    def stop(self, lie_down=True):
        """停止控制器"""
        if self.started:
            self.motion.stop()
            if lie_down:
                self.motion.lie_down()
            self.motion.quit()
            self.tracker.stop()
            self.started = False

    def _calibrate_wz_sign(self):
        """自动标定: wz > 0 时 yaw 增加 (+1) 还是减少 (-1)"""
        _, _, yaw_before = self._read_yaw()
        self.motion.move(self.gait_id, vx=0.0, wz=0.3)
        time.sleep(0.6)
        self.motion.move(self.gait_id, vx=0.0, wz=0.0)
        time.sleep(0.4)
        _, _, yaw_after = self._read_yaw()

        yaw_diff = normalize_angle(yaw_after - yaw_before)
        self.wz_sign = 1 if yaw_diff > 0 else -1
        print(f">>> 转向标定: wz>0 使 yaw {'增加' if self.wz_sign > 0 else '减少'} (sign={self.wz_sign})")

    def _read_yaw(self):
        """读取位置和偏航角

        Returns:
            (x, y, yaw) yaw 为弧度, 范围 [-pi, pi]
        """
        x, y = self.tracker.get_position_xy()
        yaw = self.tracker.get_yaw()
        return x, y, yaw

    def turn(self, angle_deg, verbose=True):
        """
        原地转向指定角度

        Args:
            angle_deg: 转向角度 (正=左转, 负=右转)
            verbose: 是否打印状态

        Returns:
            True: 到达目标角度
        """
        if not self.started:
            self.start()

        angle_rad = math.radians(angle_deg)

        if abs(angle_rad) < self.angle_tol:
            if verbose:
                print(f">>> 转角过小 ({angle_deg:.1f}°), 跳过")
            return True

        _, _, yaw_start = self._read_yaw()
        target_yaw = yaw_start + angle_rad

        if verbose:
            print(f">>> 原地转向 {angle_deg:+.1f}° (目标yaw: {math.degrees(target_yaw):+.1f}°)")

        while True:
            _, _, yaw_current = self._read_yaw()
            remaining = normalize_angle(target_yaw - yaw_current)

            if abs(remaining) < self.angle_tol:
                self.motion.stop()
                if verbose:
                    actual = math.degrees(normalize_angle(yaw_current - yaw_start))
                    print(f">>> 转向完成! 实际转了 {actual:.1f}°, 剩余误差 {math.degrees(remaining):.1f}°")
                return True

            if abs(remaining) > self.slow_threshold:
                # 大角度偏差: 固定速率
                direction = 1 if remaining > 0 else -1
                wz = self.wz_sign * self.turn_rate * direction
                wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))
            else:
                # 小角度偏差: P 控制
                wz = self.wz_sign * self.kp * remaining
                wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))

            self.motion.move(self.gait_id, vx=0.0, wz=wz)

            if verbose:
                print(f"  yaw={math.degrees(yaw_current):+.1f}° "
                      f"剩余={math.degrees(remaining):+.1f}° "
                      f"wz={wz:.2f}")

            time.sleep(self.control_period)

    def turn_to(self, target_yaw_deg, verbose=True):
        """
        转到绝对朝向

        Args:
            target_yaw_deg: 目标朝向角度 (度), 范围 [-180, 180]
            verbose: 是否打印状态

        Returns:
            True: 到达目标朝向
        """
        if not self.started:
            self.start()

        target_yaw_rad = math.radians(target_yaw_deg)

        if verbose:
            print(f">>> 转到朝向 {target_yaw_deg:+.1f}°")

        while True:
            _, _, yaw_current = self._read_yaw()
            remaining = normalize_angle(target_yaw_rad - yaw_current)

            if abs(remaining) < self.angle_tol:
                self.motion.stop()
                if verbose:
                    print(f">>> 到达朝向! 当前yaw: {math.degrees(yaw_current):+.1f}°, 误差 {math.degrees(remaining):.1f}°")
                return True

            if abs(remaining) > self.slow_threshold:
                direction = 1 if remaining > 0 else -1
                wz = self.wz_sign * self.turn_rate * direction
                wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))
            else:
                wz = self.wz_sign * self.kp * remaining
                wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, wz))

            self.motion.move(self.gait_id, vx=0.0, wz=wz)

            if verbose:
                print(f"  yaw={math.degrees(yaw_current):+.1f}° "
                      f"剩余={math.degrees(remaining):+.1f}° "
                      f"wz={wz:.2f}")

            time.sleep(self.control_period)


_ctrl_instance = None


def _get_ctrl():
    global _ctrl_instance
    if _ctrl_instance is None:
        _ctrl_instance = TurnController()
    return _ctrl_instance


def turn(angle_deg, verbose=True):
    """原地转向指定角度 (正=左转, 负=右转)"""
    ctrl = _get_ctrl()
    if not ctrl.started:
        ctrl.start()
    return ctrl.turn(angle_deg, verbose)


def turn_to(target_yaw_deg, verbose=True):
    """转到绝对朝向 (度, 范围 [-180, 180])"""
    ctrl = _get_ctrl()
    if not ctrl.started:
        ctrl.start()
    return ctrl.turn_to(target_yaw_deg, verbose)


def cleanup(lie_down=True):
    """清理控制器"""
    global _ctrl_instance
    if _ctrl_instance is not None:
        _ctrl_instance.stop(lie_down=lie_down)
        _ctrl_instance = None


if __name__ == '__main__':
    ctrl = TurnController()

    try:
        ctrl.start()

        print("\n=== 右转 90° ===")
        ctrl.turn(90)

        time.sleep(0.5)

        print("\n=== 左转 45° ===")
        ctrl.turn(-45)

        time.sleep(0.5)

        print("\n=== 转到朝向 0° ===")
        ctrl.turn_to(0)

    except KeyboardInterrupt:
        print("\n中断")

    ctrl.stop()
    print("演示完成")