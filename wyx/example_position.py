#!/usr/bin/env python3
"""
example_position.py - 位置监控使用示例
展示如何使用 position_utils 库监控机器狗位置

使用方式:
    python3 example_position.py
"""
import time
import math

# 导入位置追踪库
from position_utils import PositionTracker


def main():
    """主函数 - 演示位置监控"""
    print("创建位置追踪器...")
    tracker = PositionTracker()
    
    print("启动追踪器...")
    tracker.start()
    
    print("等待数据接收...")
    time.sleep(1.0)  # 等待接收第一帧数据
    
    print("\n开始监控位置和朝向...")
    print("按 Ctrl+C 停止\n")
    
    try:
        for i in range(100):  # 10秒
            # 获取位置
            x, y, z = tracker.get_position()
            
            # 获取朝向
            yaw_deg = tracker.get_yaw_deg()
            pitch_deg = tracker.get_pitch_deg()
            roll_deg = tracker.get_roll_deg()
            
            # 获取速度
            speed = tracker.get_speed()
            
            # 显示
            print(f"[{i+1:3d}] 位置: ({x:+7.3f}, {y:+7.3f}, {z:+7.3f}) m | "
                  f"朝向: Y={yaw_deg:+7.1f}° P={pitch_deg:+7.1f}° R={roll_deg:+7.1f}° | "
                  f"速度: {speed:+6.3f} m/s")
            
            time.sleep(0.1)
            
    except KeyboardInterrupt:
        print("\n\n监控已停止")
    
    print("停止追踪器...")
    tracker.stop()
    print("完成")


def example_get_state():
    """示例：获取完整状态"""
    tracker = PositionTracker()
    tracker.start()
    
    time.sleep(1.0)
    
    # 获取完整状态
    state = tracker.get_state()
    
    print("\n完整状态:")
    print(f"  位置: {state['position']}")
    print(f"  朝向 (弧度): {state['orientation_rpy']}")
    print(f"  朝向 (四元数): {state['orientation_quat']}")
    print(f"  世界速度: {state['velocity_world']}")
    print(f"  机体速度: {state['velocity_body']}")
    print(f"  时间戳: {state['timestamp']}")
    
    tracker.stop()


def example_print_state():
    """示例：打印状态"""
    tracker = PositionTracker()
    tracker.start()
    
    time.sleep(1.0)
    
    # 打印格式化的状态
    tracker.print_state()
    
    tracker.stop()


if __name__ == '__main__':
    main()
    
    # 取消注释以运行其他示例
    # example_get_state()
    # example_print_state()