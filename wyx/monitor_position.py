#!/usr/bin/env python3
"""
monitor_position.py - 实时监控机器狗的位置坐标和朝向方向
基于 LCM 通信，订阅 state_estimator 通道获取状态信息

使用方式:
    python3 monitor_position.py

参考文档: https://miroboticslab.github.io/blogs/#/cn/cyberdog_loco_cn
"""
import lcm
import sys
import time
import math
from threading import Thread, Lock

sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')
from state_estimator_lcmt import state_estimator_lcmt


class PositionMonitor(object):
    """
    实时监控机器狗的位置坐标和朝向方向
    
    订阅 state_estimator 通道获取:
    - p: 位置坐标 [x, y, z]
    - rpy: 欧拉角 [roll, pitch, yaw]
    - quat: 四元数 [w, x, y, z]
    """

    def __init__(self):
        # LCM 通信 - 使用端口 7669 订阅 state_estimator
        self.lc = lcm.LCM("udpm://239.255.76.67:7669?ttl=255")
        self.lc.subscribe("state_estimator", self._msg_handler)
        
        # 状态数据
        self.position = [0.0, 0.0, 0.0]  # x, y, z
        self.rpy = [0.0, 0.0, 0.0]       # roll, pitch, yaw (弧度)
        self.quaternion = [1.0, 0.0, 0.0, 0.0]  # w, x, y, z
        self.velocity_world = [0.0, 0.0, 0.0]   # 世界坐标系速度
        self.velocity_body = [0.0, 0.0, 0.0]    # 机体坐标系速度
        self.timestamp = 0
        
        # 同步锁
        self.data_lock = Lock()
        self.running = True
        self.msg_count = 0
        self.last_time = time.time()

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
            self.msg_count += 1

    def start(self):
        """启动监控"""
        print("=" * 60)
        print("机器狗位置监控器")
        print("=" * 60)
        print("LCM 地址: udpm://239.255.76.67:7669")
        print("订阅通道: state_estimator")
        print("=" * 60)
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
                vel_world = self.velocity_world.copy()
                vel_body = self.velocity_body.copy()
                count = self.msg_count
                ts = self.timestamp
            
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
            
            # 清屏并显示
            print("\033[2J\033[H")  # 清屏
            print("=" * 60)
            print("机器狗实时位置监控")
            print("=" * 60)
            print(f"时间戳: {ts}")
            print(f"更新频率: {freq:.1f} Hz")
            print("-" * 60)
            
            print("\n📍 位置坐标 (米):")
            print(f"  X: {pos[0]:+8.4f}")
            print(f"  Y: {pos[1]:+8.4f}")
            print(f"  Z: {pos[2]:+8.4f}")
            
            print("\n🧭 朝向方向 (欧拉角):")
            print(f"  Roll  (横滚): {roll_deg:+8.2f}°")
            print(f"  Pitch (俯仰): {pitch_deg:+8.2f}°")
            print(f"  Yaw   (偏航): {yaw_deg:+8.2f}°")
            
            print("\n📐 四元数:")
            print(f"  W: {quat[0]:+8.4f}")
            print(f"  X: {quat[1]:+8.4f}")
            print(f"  Y: {quat[2]:+8.4f}")
            print(f"  Z: {quat[3]:+8.4f}")
            
            print("\n🏃 速度 (米/秒):")
            print(f"  世界坐标系: X={vel_world[0]:+6.3f}  Y={vel_world[1]:+6.3f}  Z={vel_world[2]:+6.3f}")
            print(f"  机体坐标系: X={vel_body[0]:+6.3f}  Y={vel_body[1]:+6.3f}  Z={vel_body[2]:+6.3f}")
            
            print("\n" + "=" * 60)
            print("按 Ctrl+C 停止监控")
            
            time.sleep(0.1)  # 10Hz 更新显示

    def get_position(self):
        """获取当前位置"""
        with self.data_lock:
            return self.position.copy()

    def get_orientation_rpy(self):
        """获取当前朝向 (欧拉角)"""
        with self.data_lock:
            return self.rpy.copy()

    def get_orientation_quat(self):
        """获取当前朝向 (四元数)"""
        with self.data_lock:
            return self.quaternion.copy()

    def get_yaw_deg(self):
        """获取偏航角 (度)"""
        with self.data_lock:
            return math.degrees(self.rpy[2])


def main():
    """主函数"""
    monitor = PositionMonitor()
    monitor.start()


if __name__ == '__main__':
    main()