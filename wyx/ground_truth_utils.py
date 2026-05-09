#!/usr/bin/env python3
"""
ground_truth_utils.py - 机器狗仿真真实数据工具库
直接读取仿真器发布的 ground truth 数据，无估计误差

使用方式:
    from ground_truth_utils import GroundTruthTracker
    
    tracker = GroundTruthTracker()
    tracker.start()
    
    # 获取真实位置
    x, y, z = tracker.get_position()
    
    # 获取真实朝向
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
from simulator_lcmt import simulator_lcmt


class GroundTruthTracker(object):
    """
    机器狗仿真真实数据追踪器
    
    直接读取仿真器发布的 ground truth 数据，无估计误差
    """

    def __init__(self):
        # LCM 通信 - 使用默认端口 7667 订阅 simulator_state
        self.lc = lcm.LCM("udpm://239.255.76.67:7667?ttl=255")
        self.lc.subscribe("simulator_state", self._msg_handler)
        
        # 真实状态数据
        self.position = [0.0, 0.0, 0.0]
        self.quaternion = [1.0, 0.0, 0.0, 0.0]
        self.rpy = [0.0, 0.0, 0.0]
        self.yaw = 0.0  # 从四元数计算，范围 [-pi, pi]
        self.velocity = [0.0, 0.0, 0.0]
        self.velocity_body = [0.0, 0.0, 0.0]
        self.rotation_matrix = [[1,0,0],[0,1,0],[0,0,1]]
        self.angular_velocity_body = [0.0, 0.0, 0.0]
        self.angular_velocity_world = [0.0, 0.0, 0.0]
        self.sim_time = 0.0
        self.timesteps = 0
        
        # 关节数据
        self.joint_positions = [0.0] * 12
        self.joint_velocities = [0.0] * 12
        self.joint_torques = [0.0] * 12
        self.foot_forces = [0.0] * 12
        self.foot_positions = [0.0] * 12
        
        # 同步锁和控制标志
        self.data_lock = Lock()
        self.running = False
        self.recv_thread = None

    @staticmethod
    def _yaw_from_quat(quat):
        """从四元数计算偏航角，范围 [-pi, pi]，无跳变

        四元数格式: [w, x, y, z]
        yaw = atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
        """
        w, x, y, z = quat
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def _msg_handler(self, channel, data):
        """LCM 消息处理回调"""
        msg = simulator_lcmt.decode(data)
        
        with self.data_lock:
            # 位置和朝向
            self.position = list(msg.p)
            self.quaternion = list(msg.quat)
            self.rpy = list(msg.rpy)
            self.yaw = self._yaw_from_quat(self.quaternion)
            
            # 速度
            self.velocity = list(msg.v)
            self.velocity_body = list(msg.vb)
            
            # 旋转矩阵 (3x3)
            self.rotation_matrix = [
                [msg.R[0], msg.R[1], msg.R[2]],
                [msg.R[3], msg.R[4], msg.R[5]],
                [msg.R[6], msg.R[7], msg.R[8]]
            ]
            
            # 角速度
            self.angular_velocity_body = list(msg.omegab)
            self.angular_velocity_world = list(msg.omega)
            
            # 仿真时间
            self.sim_time = msg.time
            self.timesteps = msg.timesteps
            
            # 关节数据
            self.joint_positions = list(msg.q)
            self.joint_velocities = list(msg.qd)
            self.joint_torques = list(msg.tau)
            self.foot_forces = list(msg.f_foot)
            self.foot_positions = list(msg.p_foot)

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
            self.lc.handle_timeout(100)

    def get_position(self):
        """获取真实位置"""
        with self.data_lock:
            return self.position.copy()

    def get_position_xy(self):
        """获取 XY 平面位置"""
        with self.data_lock:
            return (self.position[0], self.position[1])

    def get_height(self):
        """获取高度"""
        with self.data_lock:
            return self.position[2]

    def get_orientation_rpy(self):
        """获取真实朝向 (欧拉角)"""
        with self.data_lock:
            return self.rpy.copy()

    def get_orientation_deg(self):
        """获取真实朝向 (角度)"""
        with self.data_lock:
            return [math.degrees(a) for a in self.rpy]

    def get_yaw(self):
        """获取偏航角 (弧度, 从四元数计算, 范围 [-pi, pi])"""
        with self.data_lock:
            return self.yaw

    def get_yaw_deg(self):
        """获取偏航角 (度, 从四元数计算, 范围 [-180, 180])"""
        with self.data_lock:
            return math.degrees(self.yaw)

    def get_pitch(self):
        """获取俯仰角 (弧度)"""
        with self.data_lock:
            return self.rpy[1]

    def get_pitch_deg(self):
        """获取俯仰角 (度)"""
        with self.data_lock:
            return math.degrees(self.rpy[1])

    def get_roll(self):
        """获取横滚角 (弧度)"""
        with self.data_lock:
            return self.rpy[0]

    def get_roll_deg(self):
        """获取横滚角 (度)"""
        with self.data_lock:
            return math.degrees(self.rpy[0])

    def get_orientation_quat(self):
        """获取真实四元数"""
        with self.data_lock:
            return self.quaternion.copy()

    def get_velocity_world(self):
        """获取世界坐标系速度"""
        with self.data_lock:
            return self.velocity.copy()

    def get_velocity_body(self):
        """获取机体坐标系速度"""
        with self.data_lock:
            return self.velocity_body.copy()

    def get_speed(self):
        """获取速度大小"""
        with self.data_lock:
            v = self.velocity
            return math.sqrt(v[0]**2 + v[1]**2 + v[2]**2)

    def get_rotation_matrix(self):
        """获取旋转矩阵"""
        with self.data_lock:
            return [row.copy() for row in self.rotation_matrix]

    def get_angular_velocity(self):
        """获取角速度"""
        with self.data_lock:
            return self.angular_velocity_body.copy()

    def get_joint_positions(self):
        """获取关节角度"""
        with self.data_lock:
            return self.joint_positions.copy()

    def get_joint_torques(self):
        """获取关节力矩"""
        with self.data_lock:
            return self.joint_torques.copy()

    def get_sim_time(self):
        """获取仿真时间"""
        with self.data_lock:
            return self.sim_time

    def get_state(self):
        """获取完整状态"""
        with self.data_lock:
            return {
                'position': self.position.copy(),
                'orientation_rpy': self.rpy.copy(),
                'orientation_quat': self.quaternion.copy(),
                'velocity_world': self.velocity.copy(),
                'velocity_body': self.velocity_body.copy(),
                'rotation_matrix': [row.copy() for row in self.rotation_matrix],
                'angular_velocity_body': self.angular_velocity_body.copy(),
                'angular_velocity_world': self.angular_velocity_world.copy(),
                'joint_positions': self.joint_positions.copy(),
                'joint_velocities': self.joint_velocities.copy(),
                'joint_torques': self.joint_torques.copy(),
                'foot_forces': self.foot_forces.copy(),
                'foot_positions': self.foot_positions.copy(),
                'sim_time': self.sim_time,
                'timesteps': self.timesteps
            }

    def print_state(self):
        """打印当前状态"""
        state = self.get_state()
        
        print("\n" + "=" * 60)
        print("机器狗仿真真实状态 (Ground Truth)")
        print("=" * 60)
        
        print(f"\n⏱️  仿真时间: {state['sim_time']:.3f} s")
        
        print("\n📍 真实位置 (米):")
        print(f"  X: {state['position'][0]:+8.4f}")
        print(f"  Y: {state['position'][1]:+8.4f}")
        print(f"  Z: {state['position'][2]:+8.4f}")
        
        print("\n🧭 真实朝向 (欧拉角):")
        roll, pitch, yaw = state['orientation_rpy']
        print(f"  Roll  (横滚): {math.degrees(roll):+8.2f}°")
        print(f"  Pitch (俯仰): {math.degrees(pitch):+8.2f}°")
        print(f"  Yaw   (偏航): {math.degrees(yaw):+8.2f}°")
        
        print("\n📐 真实四元数:")
        w, x, y, z = state['orientation_quat']
        print(f"  W: {w:+8.4f}  X: {x:+8.4f}  Y: {y:+8.4f}  Z: {z:+8.4f}")
        
        print("\n🏃 真实速度 (米/秒):")
        vel = state['velocity_world']
        print(f"  世界: X={vel[0]:+6.3f}  Y={vel[1]:+6.3f}  Z={vel[2]:+6.3f}")
        vel_b = state['velocity_body']
        print(f"  机体: X={vel_b[0]:+6.3f}  Y={vel_b[1]:+6.3f}  Z={vel_b[2]:+6.3f}")
        
        print("=" * 60)


# 模块级便捷函数
_tracker_instance = None


def _get_tracker():
    global _tracker_instance
    if _tracker_instance is None:
        _tracker_instance = GroundTruthTracker()
        _tracker_instance.start()
    return _tracker_instance


def get_position():
    """获取真实位置"""
    return _get_tracker().get_position()


def get_position_xy():
    """获取 XY 平面位置"""
    return _get_tracker().get_position_xy()


def get_height():
    """获取高度"""
    return _get_tracker().get_height()


def get_yaw_deg():
    """获取偏航角 (度)"""
    return _get_tracker().get_yaw_deg()


def get_orientation_rpy():
    """获取朝向 (欧拉角)"""
    return _get_tracker().get_orientation_rpy()


def get_speed():
    """获取速度"""
    return _get_tracker().get_speed()


def print_state():
    """打印状态"""
    _get_tracker().print_state()


# 测试代码
if __name__ == '__main__':
    print("测试 GroundTruthTracker...")
    
    tracker = GroundTruthTracker()
    tracker.start()
    
    try:
        for i in range(50):  # 5秒
            tracker.print_state()
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n停止测试")
    
    tracker.stop()
    print("测试完成")