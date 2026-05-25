# AGENTS.md — AI 开发指南

## 技术栈

| 组件 | 版本/说明 |
|------|----------|
| Python | 3.8+ |
| ROS2 | Galactic (rclpy) |
| LCM | 1.5.x (UDP多播通信) |
| OpenCV | 4.x (cv2, 图像处理) |
| NumPy | 1.x |
| 格式 | TOML (步态参数配置) |

## 代码规范

- **语言**: 注释和日志用中文, 变量/函数/类名用英文下划线命名
- **文件头**: 每个 .py 以 `#!/usr/bin/env python3` 开头, 接着是多行 docstring 说明功能
- **类继承模式**: 竞争任务类继承 `DogeBase`, 在 `__init__` 中设置参数和定时器, 主循环在 `control_loop` 或 `timer` 回调中
- **导入约定**: 
  - `doge_base` → `from doge_base import DogeBase, stand_up, robot_control_cmd_lcmt`
  - `motion_truth` → `from motion_truth import MotionTruth`
  - `wyx/ground_truth_utils` → `from ground_truth_utils import GroundTruthTracker`
  - `eight_neighbor_tracker` → `from eight_neighbor_tracker import EightNeighborTracker`
- **日志**: 使用 `self.get_logger().info()` / `self.get_logger().error()` (ROS2 node 方法)
- **无类型注解**: 项目不使用 type hints, 不要添加

## 文件依赖关系图

```
doge_base.py          ← 核心基础设施 (LCM + ROS2 + 相机 + 基础运动)
  ├── lcm, robot_control_cmd_lcmt, robot_control_response_lcmt
  ├── rclpy, sensor_msgs.msg.Image, cv_bridge
  └── cv2, numpy, threading

motion_list.py        ← 所有预设动作 (mode/gait_id 枚举 + 便捷方法)
  └── lcm, robot_control_cmd_lcmt, robot_control_response_lcmt

motion_truth.py       ← 闭环精确运动 (依赖真值反馈)
  ├── doge_base (Robot_Ctrl, robot_control_cmd_lcmt)
  └── wyx/ground_truth_utils (GroundTruthTracker)

eight_neighbor_tracker.py  ← 视觉循迹算法 (独立模块, 无ROS依赖)
  └── cv2, numpy

doge_step1.py         ← 竞赛任务 (继承 DogeBase)
  └── doge_base, eight_neighbor_tracker (或自定义视觉)

doge_step3.py         ← 开环控制 (继承 DogeBase)
  └── doge_base

wyx/ground_truth_utils.py  ← 真值追踪 (Lcm 订阅)
  └── lcm, simulator_lcmt

wyx/go_to_goal.py     ← 目标导航
  └── ground_truth_utils, motion_truth 或 doge_base
```

## 关键常量与参数

### LCM 通道
```python
CMD_CHANNEL     = "udpm://239.255.76.67:7671"  # 发送运动指令
RESPONSE_CHANNEL = "udpm://239.255.76.67:7667" # 接收回执 (doge_base)
STATE_CHANNEL    = "udpm://239.255.76.67:7669" # 状态估计/真值
CMD_TOPIC        = "robot_control_cmd"
RESPONSE_TOPIC   = "motion_control_cmd"         # doge_base 的订阅名
```

### 相机
```python
DEFAULT_CAMERA_TOPIC = '/rgb_camera_sensor/image_raw'
IMAGE_WIDTH  = 640
IMAGE_HEIGHT = 480
```

### 机器人控制参数
```python
# doge_base 默认步态
DEFAULT_MODE    = 11      # Locomotion (速度控制)
DEFAULT_GAIT_ID = 3       # TROT_MEDIUM
DEFAULT_HEIGHT  = 0.2     # 身体高度 (米)
DEFAULT_RPY     = [-0.2, -0.4, 0.0]  # 俯仰角前倾
STEP_HEIGHT     = [0.12, 0.12]

# life_count 机制: 每递增一次才生效一条新指令 (最多 +127 回卷)
```

### 运动模式 (mode)
| mode | 名称 | 说明 |
|------|------|------|
| 7 | PureDamper | 卸力趴下 |
| 11 | Locomotion | 速度行走 (设置 vel_des) |
| 12 | RecoveryStand | 起身站立 |
| 21 | PositionInterpolation | 位置插值 (设置 pos_des/rpy_des) |
| 62 | ShakeHand | 握手 |
| 64 | TwolegStand | 双腿站立 |

### 步态ID (gait_id)
| id | 名称 | 说明 |
|----|------|------|
| 0 | — | 非行走模式默认值 |
| 3 | TROT_MEDIUM | 中速对角小跑 (常用) |
| 10 | TROT_FAST | 快速对角小跑 |
| 26 | 自变频 | 自适应步频 |
| 27 | TROT_SLOW | 慢速对角小跑 |

### 视觉追踪默认参数
```python
# 黄色 HSV 范围
YELLOW_LOWER = np.array([20, 80, 80])
YELLOW_UPPER = np.array([35, 255, 255])

# PID 参数 (eight_neighbor_tracker.py)
Kp_lateral = 0.0025
Kp_heading = 1.8
Kd_heading = 0.35
Kp_curve   = 0.08
Ki_integral = 0.0008
steer_alpha = 0.55

# 转向限幅
MAX_STEER = 0.25    # eight_neighbor_tracker
MAX_STEER = 0.15    # doge_step1 简易版
```

### 导航与位置追踪
```python
# 坐标系: X=前方, Y=左侧, Z=上方
# 偏航角: 左转为正 (弧度/度)

# LCM 通道 (wyx/)
ESTIMATOR_CHANNEL = "udpm://239.255.76.67:7669"
ESTIMATOR_TOPIC   = "state_estimator"    # 卡尔曼估计 (有漂移)
SIMULATOR_TOPIC   = "simulator_state"    # 真值 (无误差, 推荐)
```

## 开发新竞赛任务 (Step-by-Step)

### 模式 A: 继承 DogeBase (简单)

```python
#!/usr/bin/env python3
"""
doge_stepX.py - 任务X: <描述>
"""
import rclpy
import time
from doge_base import DogeBase, stand_up, robot_control_cmd_lcmt

class MyTask(DogeBase):
    def __init__(self):
        super().__init__(node_name='doge_stepX')
        self.control_timer = self.create_timer(0.05, self.control_loop)

    def control_loop(self):
        # 周期性控制逻辑
        # 使用 self._send_vel_cmd(vx, vy, wz) 发送速度指令
        pass

def main(args=None):
    rclpy.init(args=args)
    task = MyTask()
    msg = robot_control_cmd_lcmt()
    stand_up(task.lcm_ctrl, msg)
    # ... 执行任务
    rclpy.spin(task)  # 或手动循环
    task.shutdown()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### 模式 B: 使用 MotionTruth (精确闭环)

```python
from motion_truth import MotionTruth

mt = MotionTruth()
mt.start()
mt.forward(2.0)        # 精确2米 (靠真值反馈)
mt.go_to(3.0, 4.0)     # 导航
mt.quit()
```

### 模式 C: 视觉循迹任务

```python
from doge_base import DogeBase
from eight_neighbor_tracker import EightNeighborTracker

class VisionTask(DogeBase):
    def __init__(self):
        super().__init__()
        self.tracker = EightNeighborTracker()
        self.control_timer = self.create_timer(0.05, self.control_loop)

    def control_loop(self):
        img = self.get_latest_image()
        if img is not None:
            result = self.tracker.process_frame(img)
            steer = result['steer']
            # 用 steer 控制转向
            self._send_vel_cmd(0.3, 0.0, steer)
```

## 关键注意事项

1. **life_count 必须递增**: 每条新指令 life_count+1 才生效，回卷逻辑见 `doge_base.py:76-78`
2. **LCM 需要网络多播权限**: 运行前确认防火墙/网络允许 UDP 多播
3. **`doge_base.py` 和 `motion_list.py` 的 Robot_Ctrl 有差异**: 
   - `doge_base` 订阅 `motion_control_cmd` (新接口), 发送 `robot_control_cmd`
   - `main.py/slope.py` 中旧版订阅 `robot_control_response` (老接口)
   - 新代码统一用 `doge_base` 的版本
4. **`sys.path.insert`**: `motion_list.py` 顶部有硬编码路径 `/home/cyberdog_sim/src/...`, 部署时需调整或通过 PYTHONPATH 解决
5. **仿真 vs 真机**: `wyx/ground_truth_utils.py` 只在仿真器中可用, 真机用 `position_utils.py`
6. **ROS2 节点名唯一**: 继承 DogeBase 时必须传不同的 `node_name`, 否则冲突
7. **`_send_vel_cmd` vs 直接构造 msg**: `_send_vel_cmd` 会自动设置 mode=11/gait_id=3, 如需其他步态需手动构造 msg
8. **定时器回调线程安全**: `doge_step1.py` 中图像回调和控制循环在不同线程, 用 `threading.Lock` 保护共享变量

## 调试技巧

```bash
# 查看 LCM 消息 (需安装 lcm 工具)
lcm-logger -c robot_control_cmd

# 运行单个任务测试
python3 test/test_trot_fast.py

# 测试视觉追踪 (脱离ROS)
python3 -c "
from eight_neighbor_tracker import EightNeighborTracker
import cv2
t = EightNeighborTracker()
img = cv2.imread('test.jpg')
r = t.process_frame(img)
print(r['steer'])
"
```

## 常见问题

- **`module 'lcm' has no attribute 'LCM'`**: 确认 pip install lcm (不是 lcm-python 等)
- **`No module named 'robot_control_cmd_lcmt'`**: 将 LCM 生成的 .py 文件放到项目根目录或调整 PYTHONPATH
- **相机无图像**: 检查话题名 `/rgb_camera_sensor/image_raw` 是否与实际发布一致, QOS 设为 BEST_EFFORT
- **指令不生效**: 确认 life_count 已递增, 确认 mode/gait_id 在支持列表中
