#!/usr/bin/env python3
"""
position_utils.py - 机器狗位置和朝向工具库
基于 LCM 通信，提供位置和朝向的实时获取

使用方式:
    from position_utils import PositionTracker
    
    tracker = PositionTracker()
    tracker.start()
    
    # 获取位置
    x, y, z = tracker.get_position()
    
    # 获取朝向
    roll, pitch, yaw = tracker.get_orientation_rpy()
    yaw_deg = tracker.get_yaw_deg()
    
    # 停止
    tracker.stop()
"""
import lcm
import sys
import time
import math
from threading import Thread, Lock

sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')
from state_estimator_lcmt import state_estimator_lcmt


class PositionTracker(object):
    """
    机器狗位置和朝向追踪器
    
    提供实时的位置和朝向信息获取
    """

    def __init__(self):
        # LCM 通信 - 使用端口 7669 订阅 state_estimator
        self.lc = lcm.LCM("udpm://239.255.76.67:7669?ttl=255")
        self.lc.subscribe("state_estimator", self._msg_handler)
        
        # 状态数据
        self.position = [0.0, 0.0, 0.0]  # x, y, z
        self.rpy = [0.0, 0.0, 0.0]       # roll, pitch, yaw (弧度)
        self.quaternion = [1.0, 0.0, 0.0, 0.0]  # w, x, y, z
        self.velocity_world = [0.0, 0.0, 0.0]
        self.velocity_body = [0.0, 0.0, 0.0]
        self.timestamp = 0
        
        # 同步锁和控制标志
        self.data_lock = Lock()
        self.running = False
        self.recv_thread = None

    def _msg_handler(self, channel, data):
        """LCM 消息处理回调"""
        msg = state_estimator_lcmt.decode(data)
        
        with self.data_lock:
            self.position = list(msg.p)
            self.rpy = list(msg.rpy)
            self.quaternion = list(msg.quat)
            self.velocity_world = list(msg.vWorld)
            self.velocity_body = list(msg.vBody)
            self.timestamp = msg.timestamp

    def start(self):
        """启动追踪器"""
        if self.running:
            return
        
        self.running = True
        self.recv_thread = Thread(target=self._receive_loop)
        self.recv_thread.daemon = True
        self.recv_thread.start()

    def stop(self):
        """停止追踪器"""
        self.running = False
        if self.recv_thread:
            self.recv_thread.join(timeout=1.0)

    def _receive_loop(self):
        """LCM 接收循环"""
        while self.running:
            self.lc.handle_timeout(100)  # 100ms 超时

    def get_position(self):
        """
        获取当前位置坐标
        
        Returns:
            list: [x, y, z] 位置 (米)
        """
        with self.data_lock:
            return self.position.copy()

    def get_position_xy(self):
        """
        获取 XY 平面位置
        
        Returns:
            tuple: (x, y) 位置 (米)
        """
        with self.data_lock:
            return (self.position[0], self.position[1])

    def get_height(self):
        """
        获取当前高度
        
        Returns:
            float: 高度 (米)
        """
        with self.data_lock:
            return self.position[2]

    def get_orientation_rpy(self):
        """
        获取当前朝向 (欧拉角)
        
        Returns:
            list: [roll, pitch, yaw] (弧度)
        """
        with self.data_lock:
            return self.rpy.copy()

    def get_orientation_deg(self):
        """
        获取当前朝向 (角度)
        
        Returns:
            list: [roll, pitch, yaw] (度)
        """
        with self.data_lock:
            return [math.degrees(angle) for angle in self.rpy]

    def get_yaw(self):
        """
        获取偏航角 (弧度)
        
        Returns:
            float: 偏航角 (弧度)
        """
        with self.data_lock:
            return self.rpy[2]

    def get_yaw_deg(self):
        """
        获取偏航角 (度)
        
        Returns:
            float: 偏航角 (度)
        """
        with self.data_lock:
            return math.degrees(self.rpy[2])

    def get_pitch(self):
        """
        获取俯仰角 (弧度)
        
        Returns:
            float: 俯仰角 (弧度)
        """
        with self.data_lock:
            return self.rpy[1]

    def get_pitch_deg(self):
        """
        获取俯仰角 (度)
        
        Returns:
            float: 俯仰角 (度)
        """
        with self.data_lock:
            return math.degrees(self.rpy[1])

    def get_roll(self):
        """
        获取横滚角 (弧度)
        
        Returns:
            float: 横滚角 (弧度)
        """
        with self.data_lock:
            return self.rpy[0]

    def get_roll_deg(self):
        """
        获取横滚角 (度)
        
        Returns:
            float: 横滚角 (度)
        """
        with self.data_lock:
            return math.degrees(self.rpy[0])

    def get_orientation_quat(self):
        """
        获取当前朝向 (四元数)
        
        Returns:
            list: [w, x, y, z] 四元数
        """
        with self.data_lock:
            return self.quaternion.copy()

    def get_velocity_world(self):
        """
        获取世界坐标系速度
        
        Returns:
            list: [vx, vy, vz] 速度 (米/秒)
        """
        with self.data_lock:
            return self.velocity_world.copy()

    def get_velocity_body(self):
        """
        获取机体坐标系速度
        
        Returns:
            list: [vx, vy, vz] 速度 (米/秒)
        """
        with self.data_lock:
            return self.velocity_body.copy()

    def get_speed(self):
        """
        获取当前速度大小
        
        Returns:
            float: 速度大小 (米/秒)
        """
        with self.data_lock:
            vel = self.velocity_world
            return math.sqrt(vel[0]**2 + vel[1]**2 + vel[2]**2)

    def get_state(self):
        """
        获取完整状态
        
        Returns:
            dict: 包含位置、朝向、速度等信息的字典
        """
        with self.data_lock:
            return {
                'position': self.position.copy(),
                'orientation_rpy': self.rpy.copy(),
                'orientation_quat': self.quaternion.copy(),
                'velocity_world': self.velocity_world.copy(),
                'velocity_body': self.velocity_body.copy(),
                'timestamp': self.timestamp
            }

    def print_state(self):
        """打印当前状态"""
        state = self.get_state()
        
        print("\n" + "=" * 50)
        print("机器狗状态")
        print("=" * 50)
        
        print("\n📍 位置坐标 (米):")
        print(f"  X: {state['position'][0]:+8.4f}")
        print(f"  Y: {state['position'][1]:+8.4f}")
        print(f"  Z: {state['position'][2]:+8.4f}")
        
        print("\n🧭 朝向方向 (欧拉角):")
        roll, pitch, yaw = state['orientation_rpy']
        print(f"  Roll  (横滚): {math.degrees(roll):+8.2f}°")
        print(f"  Pitch (俯仰): {math.degrees(pitch):+8.2f}°")
        print(f"  Yaw   (偏航): {math.degrees(yaw):+8.2f}°")
        
        print("\n🏃 速度 (米/秒):")
        vel = state['velocity_world']
        print(f"  X: {vel[0]:+6.3f}")
        print(f"  Y: {vel[1]:+6.3f}")
        print(f"  Z: {vel[2]:+6.3f}")
        
        print("=" * 50)


# 模块级便捷函数
_tracker_instance = None


def _get_tracker():
    global _tracker_instance
    if _tracker_instance is None:
        _tracker_instance = PositionTracker()
        _tracker_instance.start()
    return _tracker_instance


def get_position():
    """获取当前位置"""
    return _get_tracker().get_position()


def get_position_xy():
    """获取 XY 平面位置"""
    return _get_tracker().get_position_xy()


def get_height():
    """获取当前高度"""
    return _get_tracker().get_height()


def get_yaw_deg():
    """获取偏航角 (度)"""
    return _get_tracker().get_yaw_deg()


def get_orientation_rpy():
    """获取朝向 (欧拉角)"""
    return _get_tracker().get_orientation_rpy()


def get_speed():
    """获取当前速度"""
    return _get_tracker().get_speed()


def print_state():
    """打印当前状态"""
    _get_tracker().print_state()


# 测试代码
if __name__ == '__main__':
    print("测试 PositionTracker...")
    
    tracker = PositionTracker()
    tracker.start()
    
    try:
        for i in range(50):  # 5秒
            tracker.print_state()
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n停止测试")
    
    tracker.stop()
    print("测试完成")