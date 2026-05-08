#!/usr/bin/env python3
"""
example_ground_truth.py - 仿真真实数据监控使用示例
展示如何使用 ground_truth_utils 库监控机器狗的真实位置

使用方式:
    python3 example_ground_truth.py
"""
import time
import math

# 导入真实数据追踪库
from ground_truth_utils import GroundTruthTracker


def main():
    """主函数 - 演示真实数据监控"""
    print("创建真实数据追踪器...")
    tracker = GroundTruthTracker()
    
    print("启动追踪器...")
    tracker.start()
    
    print("等待数据接收...")
    time.sleep(1.0)  # 等待接收第一帧数据
    
    print("\n开始监控真实位置和朝向...")
    print("按 Ctrl+C 停止\n")
    
    try:
        for i in range(200):  # 20秒
            # 获取真实位置
            x, y, z = tracker.get_position()
            
            # 获取真实朝向
            yaw_deg = tracker.get_yaw_deg()
            pitch_deg = tracker.get_pitch_deg()
            roll_deg = tracker.get_roll_deg()
            
            # 获取真实速度
            speed = tracker.get_speed()
            vel = tracker.get_velocity_world()
            
            # 获取仿真时间
            sim_time = tracker.get_sim_time()
            
            # 显示
            print(f"[{i+1:3d}] 仿真时间: {sim_time:6.2f}s | "
                  f"位置: ({x:+8.4f}, {y:+8.4f}, {z:+8.4f}) m | "
                  f"朝向: Y={yaw_deg:+8.2f}° P={pitch_deg:+8.1f}° R={roll_deg:+8.1f}° | "
                  f"速度: {speed:+6.3f} m/s")
            
            time.sleep(0.1)
            
    except KeyboardInterrupt:
        print("\n\n监控已停止")
    
    print("停止追踪器...")
    tracker.stop()
    print("完成")


def example_get_state():
    """示例：获取完整状态"""
    tracker = GroundTruthTracker()
    tracker.start()
    
    time.sleep(1.0)
    
    # 获取完整状态
    state = tracker.get_state()
    
    print("\n完整真实状态:")
    print(f"  仿真时间: {state['sim_time']:.3f} s")
    print(f"  位置: {state['position']}")
    print(f"  朝向 (弧度): {state['orientation_rpy']}")
    print(f"  朝向 (四元数): {state['orientation_quat']}")
    print(f"  世界速度: {state['velocity_world']}")
    print(f"  机体速度: {state['velocity_body']}")
    print(f"  旋转矩阵: {state['rotation_matrix']}")
    print(f"  角速度: {state['angular_velocity_body']}")
    print(f"  关节角度: {state['joint_positions']}")
    print(f"  关节力矩: {state['joint_torques']}")
    
    tracker.stop()


def example_compare_with_estimated():
    """示例：对比真实数据和估计数据"""
    from position_utils import PositionTracker as EstimatorTracker
    
    print("创建两个追踪器...")
    gt_tracker = GroundTruthTracker()
    est_tracker = EstimatorTracker()
    
    gt_tracker.start()
    est_tracker.start()
    
    time.sleep(1.0)
    
    print("\n对比真实数据 vs 估计数据:")
    print("时间 | 真实位置 | 估计位置 | 误差")
    print("-" * 70)
    
    try:
        for i in range(50):
            gt_pos = gt_tracker.get_position()
            est_pos = est_tracker.get_position()
            
            error_x = gt_pos[0] - est_pos[0]
            error_y = gt_pos[1] - est_pos[1]
            error_z = gt_pos[2] - est_pos[2]
            
            print(f"{i+1:3d} | "
                  f"({gt_pos[0]:+7.3f}, {gt_pos[1]:+7.3f}, {gt_pos[2]:+7.3f}) | "
                  f"({est_pos[0]:+7.3f}, {est_pos[1]:+7.3f}, {est_pos[2]:+7.3f}) | "
                  f"({error_x:+6.3f}, {error_y:+6.3f}, {error_z:+6.3f})")
            
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n停止对比")
    
    gt_tracker.stop()
    est_tracker.stop()


if __name__ == '__main__':
    main()
    
    # 取消注释以运行其他示例
    # example_get_state()
    # example_compare_with_estimated()