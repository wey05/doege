#!/usr/bin/env python3
"""
test_lcm.py - 测试 LCM 消息接收
用于调试和验证 LCM 通道是否正常工作
"""
import lcm
import sys
import time

sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')

# 测试不同的通道和端口组合
test_configs = [
    {"port": 7667, "channel": "simulator_state", "type": "simulator_lcmt"},
    {"port": 7669, "channel": "state_estimator", "type": "state_estimator_lcmt"},
    {"port": 7669, "channel": "simulator_state", "type": "simulator_lcmt"},
]


def test_channel(port, channel, type_name):
    """测试指定通道是否能收到消息"""
    print(f"\n测试: 端口={port}, 通道={channel}, 类型={type_name}")
    print("-" * 50)
    
    try:
        # 导入消息类型
        if type_name == "simulator_lcmt":
            from simulator_lcmt import simulator_lcmt as msg_type
        elif type_name == "state_estimator_lcmt":
            from state_estimator_lcmt import state_estimator_lcmt as msg_type
        else:
            print(f"未知消息类型: {type_name}")
            return
        
        # 创建 LCM 实例
        lc = lcm.LCM(f"udpm://239.255.76.67:{port}?ttl=255")
        
        # 订阅通道
        received = [False]
        count = [0]
        
        def handler(channel, data):
            msg = msg_type.decode(data)
            received[0] = True
            count[0] += 1
            if count[0] <= 3:  # 只打印前3条消息
                print(f"  收到消息 #{count[0]}")
                if hasattr(msg, 'p'):
                    print(f"    位置: {msg.p}")
                if hasattr(msg, 'rpy'):
                    print(f"    朝向: {msg.rpy}")
                if hasattr(msg, 'quat'):
                    print(f"    四元数: {msg.quat}")
        
        lc.subscribe(channel, handler)
        
        # 等待消息
        print(f"等待消息 (3秒)...")
        start_time = time.time()
        while time.time() - start_time < 3.0:
            lc.handle_timeout(100)
        
        if received[0]:
            print(f"✓ 成功接收到 {count[0]} 条消息")
        else:
            print(f"✗ 未收到消息")
            
    except Exception as e:
        print(f"错误: {e}")


def main():
    """主函数"""
    print("=" * 60)
    print("LCM 消息接收测试")
    print("=" * 60)
    
    for config in test_configs:
        test_channel(config["port"], config["channel"], config["type"])
    
    print("\n" + "=" * 60)
    print("测试完成")
    print("=" * 60)


if __name__ == '__main__':
    main()