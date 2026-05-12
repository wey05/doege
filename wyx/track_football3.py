#!/usr/bin/env python3
"""
track_football3.py - 通过 Gazebo /model_states 话题追踪 football3 的位置

从 Gazebo 仿真器直接读取模型位姿，可追踪 football3 及场景中其他模型坐标。

使用方式:
    from wyx.track_football3 import ObjectTracker

    tracker = ObjectTracker()
    tracker.start()

    # 获取 football3 坐标
    x, y, z = tracker.get_football3_position()

    # 获取 football3 的 XY 坐标
    x, y = tracker.get_football3_xy()

    # 按名称查询任意模型
    pos = tracker.get_model_position("coke")

    tracker.stop()

便捷函数 (无需手动管理 tracker 生命周期):
    from wyx.track_football3 import get_football3_position, get_football3_xy
    print(get_football3_position())
"""
import rclpy
from rclpy.node import Node
from gazebo_msgs.msg import ModelStates
from threading import Thread, Lock
import time


class ObjectTracker(object):
    """
    Gazebo 模型位姿追踪器

    订阅 /gazebo/model_states 话题，获取场景中所有模型的实时位姿。
    """

    def __init__(self):
        # 每个实例独立创建 ROS2 上下文和节点，避免与外部 rclpy.init 冲突
        if not rclpy.ok():
            rclpy.init(args=[])

        self._node = Node('object_tracker')
        self._node.create_subscription(
            ModelStates,
            '/gazebo/model_states',
            self._model_states_callback,
            10
        )

        # 存储: {模型名: (x, y, z)}
        self._model_positions = {}
        self._data_lock = Lock()
        self._data_received = False
        self._running = False
        self._spin_thread = None

    def _model_states_callback(self, msg):
        """解析 ModelStates 消息，存入字典"""
        with self._data_lock:
            for name, pose in zip(msg.name, msg.pose):
                self._model_positions[name] = (
                    pose.position.x,
                    pose.position.y,
                    pose.position.z
                )
            self._data_received = True

    def start(self):
        """启动追踪器，在后台线程中 spin ROS2"""
        if self._running:
            return

        self._running = True
        self._spin_thread = Thread(target=self._spin_loop)
        self._spin_thread.daemon = True
        self._spin_thread.start()

        # 等待第一帧数据
        waited = 0
        while not self._data_received and waited < 30:
            time.sleep(0.1)
            waited += 1

    def stop(self):
        """停止追踪器"""
        self._running = False
        if self._spin_thread:
            self._spin_thread.join(timeout=2.0)
        if self._node:
            self._node.destroy_node()

    def _spin_loop(self):
        """ROS2 spin 循环"""
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(self._node)
        while self._running and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)

    def get_football3_position(self):
        """获取 football3 的世界坐标，返回 (x, y, z)，未收到数据返回 None"""
        return self.get_model_position("football3")

    def get_football3_xy(self):
        """获取 football3 的 XY 平面坐标，返回 (x, y)，未收到数据返回 None"""
        pos = self.get_model_position("football3")
        if pos is None:
            return None
        return (pos[0], pos[1])

    def get_model_position(self, model_name):
        """按名称获取任意模型的世界坐标，返回 (x, y, z) 或 None"""
        with self._data_lock:
            return self._model_positions.get(model_name)

    def get_all_models(self):
        """获取场景中所有模型名列表"""
        with self._data_lock:
            return list(self._model_positions.keys())

    def get_all_positions(self):
        """获取所有模型的坐标字典 {模型名: (x, y, z)}"""
        with self._data_lock:
            return self._model_positions.copy()

    def is_data_ready(self):
        """检查是否已接收到数据"""
        with self._data_lock:
            return self._data_received

    def print_football3_state(self):
        """打印 football3 当前状态"""
        pos = self.get_model_position("football3")
        if pos is None:
            print("football3: 暂无数据")
            return

        with self._data_lock:
            all_models = list(self._model_positions.keys())

        print("\n" + "=" * 50)
        print("football3 位姿 (Gazebo 真实值)")
        print("=" * 50)
        print(f"  X: {pos[0]:+8.4f}")
        print(f"  Y: {pos[1]:+8.4f}")
        print(f"  Z: {pos[2]:+8.4f}")
        print(f"\n场景中共 {len(all_models)} 个模型: {', '.join(all_models[:8])}...")
        print("=" * 50)


# 模块级单例和便捷函数
_tracker_instance = None


def _get_tracker():
    """懒加载全局 tracker 单例"""
    global _tracker_instance
    if _tracker_instance is None:
        _tracker_instance = ObjectTracker()
        _tracker_instance.start()
    return _tracker_instance


def get_football3_position():
    """便捷函数：获取 football3 坐标"""
    return _get_tracker().get_football3_position()


def get_football3_xy():
    """便捷函数：获取 football3 XY 坐标"""
    return _get_tracker().get_football3_xy()


def get_model_position(model_name):
    """便捷函数：按名称获取任意模型坐标"""
    return _get_tracker().get_model_position(model_name)


# 测试代码
if __name__ == '__main__':
    print("测试 ObjectTracker — 追踪 football3...")
    print()

    tracker = ObjectTracker()
    tracker.start()

    if not tracker.is_data_ready():
        print("等待数据超时，请确认 Gazebo 仿真已启动且 /gazebo/model_states 正在发布")
        tracker.stop()
        exit(1)

    print("已接收到数据，开始监控...\n")

    try:
        for i in range(100):  # 10 秒
            tracker.print_football3_state()

            # 同时演示通用查询
            coke_pos = tracker.get_model_position("coke")
            if coke_pos is not None:
                print(f"  [coke]    X={coke_pos[0]:+8.4f}  Y={coke_pos[1]:+8.4f}  Z={coke_pos[2]:+8.4f}")

            football2_pos = tracker.get_model_position("football2")
            if football2_pos is not None:
                print(f"  [football2] X={football2_pos[0]:+8.4f}  Y={football2_pos[1]:+8.4f}  Z={football2_pos[2]:+8.4f}")

            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n手动停止")

    tracker.stop()
    print("测试完成")
