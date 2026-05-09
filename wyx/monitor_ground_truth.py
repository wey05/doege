#!/usr/bin/env python3
"""
monitor_ground_truth.py - 实时监控机器狗的仿真真实数据
直接读取仿真器发布的 ground truth 数据，无估计误差

使用方式:
    python3 monitor_ground_truth.py

数据来源:
    - LCM 通道: simulator_state
    - 消息类型: simulator_lcmt
    - 包含真实位置、朝向、速度等仿真数据
"""
import lcm
import sys
import time
import math
from threading import Thread, Lock

sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')
from simulator_lcmt import simulator_lcmt


class GroundTruthMonitor(object):
    """
    仿真真实数据监控器
    
    直接读取仿真器发布的 ground truth 数据：
    - p: 真实位置 [x, y, z]
    - quat: 真实四元数 [w, x, y, z]
    - rpy: 真实欧拉角 [roll, pitch, yaw]
    - v: 真实速度 [vx, vy, vz]
    - R: 旋转矩阵 [3x3]
    """

    def __init__(self):
        # LCM 通信 - 使用默认端口 7667 订阅 simulator_state
        self.lc = lcm.LCM("udpm://239.255.76.67:7667?ttl=255")
        self.lc.subscribe("simulator_state", self._msg_handler)
        
        # 真实状态数据
        self.position = [0.0, 0.0, 0.0]  # 真实位置 [x, y, z]
        self.quaternion = [1.0, 0.0, 0.0, 0.0]  # 真实四元数 [w, x, y, z]
        self.rpy = [0.0, 0.0, 0.0]  # 真实欧拉角 [roll, pitch, yaw]
        self.yaw = 0.0  # 从四元数计算的偏航角，范围 [-pi, pi]
        self.velocity = [0.0, 0.0, 0.0]  # 真实速度 [vx, vy, vz]
        self.velocity_body = [0.0, 0.0, 0.0]  # 机体坐标系速度
        self.rotation_matrix = [[1,0,0],[0,1,0],[0,0,1]]  # 旋转矩阵
        self.angular_velocity_body = [0.0, 0.0, 0.0]  # 机体角速度
        self.angular_velocity_world = [0.0, 0.0, 0.0]  # 世界角速度
        self.sim_time = 0.0  # 仿真时间
        self.timesteps = 0  # 时间步
        
        # 关节数据
        self.joint_positions = [0.0] * 12  # 关节角度
        self.joint_velocities = [0.0] * 12  # 关节角速度
        self.joint_torques = [0.0] * 12  # 关节力矩
        self.foot_forces = [0.0] * 12  # 足部力
        self.foot_positions = [0.0] * 12  # 足部位置
        
        # 同步锁
        self.data_lock = Lock()
        self.running = True
        self.msg_count = 0
        self.last_time = time.time()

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
            
            self.msg_count += 1

    def start(self):
        """启动监控"""
        print("=" * 70)
        print("机器狗仿真真实数据监控器 (Ground Truth)")
        print("=" * 70)
        print("LCM 地址: udpm://239.255.76.67:7669")
        print("订阅通道: simulator_state")
        print("数据类型: simulator_lcmt (仿真器真实数据)")
        print("=" * 70)
        print("\n按 Ctrl+C 停止监控\n")
        
        # 启动接收线程
        self.recv_thread = Thread(target=self._receive_loop)
        self.recv_thread.daemon = True
        self.recv_thread.start()
        
        # 主线程显示数据
        try:
            self._display_loop()
        except KeyboardInterrupt:
            print("\n\n监控已停止")
            self.running = False

    def _receive_loop(self):
        """LCM 接收循环"""
        while self.running:
            self.lc.handle_timeout(100)  # 100ms 超时

    def _display_loop(self):
        """数据显示循环"""
        freq = 0.0
        while self.running:
            with self.data_lock:
                pos = self.position.copy()
                rpy = self.rpy.copy()
                quat = self.quaternion.copy()
                vel = self.velocity.copy()
                vel_body = self.velocity_body.copy()
                omega_body = self.angular_velocity_body.copy()
                sim_t = self.sim_time
                count = self.msg_count
                
                # 关节数据
                q = self.joint_positions.copy()
                tau = self.joint_torques.copy()
            
            # 计算更新频率
            current_time = time.time()
            elapsed = current_time - self.last_time
            if elapsed >= 1.0:
                freq = count / elapsed
                self.last_time = current_time
                self.msg_count = 0
            
            # 转换为角度
            roll_deg = math.degrees(rpy[0])
            pitch_deg = math.degrees(rpy[1])
            yaw_deg = math.degrees(rpy[2])
            
            # 计算偏航角（度）
            yaw_heading = yaw_deg % 360
            if yaw_heading > 180:
                yaw_heading -= 360
            
            # 清屏并显示
            print("\033[2J\033[H")  # 清屏
            print("=" * 70)
            print("机器狗仿真真实数据监控 (Ground Truth - 无估计误差)")
            print("=" * 70)
            print(f"仿真时间: {sim_t:.3f} s | 更新频率: {freq:.1f} Hz")
            print("-" * 70)
            
            print("\n📍 真实位置坐标 (米):")
            print(f"  X: {pos[0]:+10.4f}  (前进方向)")
            print(f"  Y: {pos[1]:+10.4f}  (左右方向)")
            print(f"  Z: {pos[2]:+10.4f}  (高度)")
            
            print("\n🧭 真实朝向方向:")
            print(f"  Roll  (横滚): {roll_deg:+10.2f}°")
            print(f"  Pitch (俯仰): {pitch_deg:+10.2f}°")
            print(f"  Yaw   (偏航): {yaw_deg:+10.2f}°  (航向角: {yaw_heading:+.1f}°)")
            
            print("\n📐 真实四元数 [w, x, y, z]:")
            print(f"  W: {quat[0]:+10.6f}")
            print(f"  X: {quat[1]:+10.6f}")
            print(f"  Y: {quat[2]:+10.6f}")
            print(f"  Z: {quat[3]:+10.6f}")
            
            print("\n🏃 真实速度 (米/秒):")
            print(f"  世界坐标系: X={vel[0]:+7.3f}  Y={vel[1]:+7.3f}  Z={vel[2]:+7.3f}")
            print(f"  机体坐标系: X={vel_body[0]:+7.3f}  Y={vel_body[1]:+7.3f}  Z={vel_body[2]:+7.3f}")
            
            print("\n🔄 角速度 (弧度/秒):")
            print(f"  机体坐标系: X={omega_body[0]:+7.3f}  Y={omega_body[1]:+7.3f}  Z={omega_body[2]:+7.3f}")
            
            print("\n🦿 关节状态 (弧度):")
            print(f"  前左腿: 髋={q[0]:+6.3f}  大腿={q[1]:+6.3f}  小腿={q[2]:+6.3f}")
            print(f"  前右腿: 髋={q[3]:+6.3f}  大腿={q[4]:+6.3f}  小腿={q[5]:+6.3f}")
            print(f"  后左腿: 髋={q[6]:+6.3f}  大腿={q[7]:+6.3f}  小腿={q[8]:+6.3f}")
            print(f"  后右腿: 髋={q[9]:+6.3f}  大腿={q[10]:+6.3f}  小腿={q[11]:+6.3f}")
            
            print("\n" + "=" * 70)
            print("按 Ctrl+C 停止监控")
            
            time.sleep(0.05)  # 20Hz 更新显示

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
_monitor_instance = None


def _get_monitor():
    global _monitor_instance
    if _monitor_instance is None:
        _monitor_instance = GroundTruthMonitor()
        _monitor_instance.start()
    return _monitor_instance


def get_position():
    """获取真实位置"""
    return _get_monitor().get_position()


def get_position_xy():
    """获取 XY 平面位置"""
    return _get_monitor().get_position_xy()


def get_height():
    """获取高度"""
    return _get_monitor().get_height()


def get_yaw_deg():
    """获取偏航角 (度)"""
    return _get_monitor().get_yaw_deg()


def get_orientation_rpy():
    """获取朝向 (欧拉角)"""
    return _get_monitor().get_orientation_rpy()


def get_speed():
    """获取速度"""
    return _get_monitor().get_speed()


def print_state():
    """打印状态"""
    _get_monitor().print_state()


# 主函数
def main():
    """主函数"""
    monitor = GroundTruthMonitor()
    monitor.start()


if __name__ == '__main__':
    main()