# CyberDog 2 竞赛控制项目 (mi-ultra-team)

基于 ROS2 + LCM 的铁蛋2四足机器人竞赛控制代码库，包含视觉循迹、导航定位、自定义步态、开闭环控制等模块。

## 系统架构

```
NX应用板/外接PC (用户程序)
    │
    ├─ ROS2 (rclpy) ─── 相机图像订阅, 定时器控制循环
    │
    └─ LCM (UDP多播) ─── 向 M813 运控板发送运动指令
                              │
                              ▼
                         M813 运控板
                         (运动控制/步态生成/伺服)
```

LCM 控制通道:
| 方向 | 多播地址 | 通道名 | 用途 |
|------|---------|--------|------|
| 发送 → | `udpm://239.255.76.67:7671` | `robot_control_cmd` | 运动指令 |
| 接收 ← | `udpm://239.255.76.67:7667` | `motion_control_cmd` | 运动回执 |
| 接收 ← | `udpm://239.255.76.67:7669` | `state_estimator` / `simulator_state` | 里程计/真值 |

## 目录结构

```
.
├── doge_base.py              # 核心库: LCM通信封装 + 相机 + 基础运动API
├── motion_list.py            # 预设动作完整封装 (站立/行走/舞蹈/后空翻等)
├── motion_truth.py           # 基于 Ground Truth 的精确闭环运动控制
├── eight_neighbor_tracker.py # 八邻域边界追踪视觉循迹算法
│
├── doge_step1.py             # 竞赛任务1: 石板路 + 黄线循迹 (视觉闭环)
├── doge_step2.py             # 竞赛任务2
├── doge_step3.py             # 竞赛任务3: S弯道 (开环推算)
├── doge_step5.py             # 竞赛任务5
├── main.py                   # LCM通信基础示例 (手动发指令)
│
├── slope.py                  # 斜坡/台阶场景
├── stone.py                  # 石板路场景
├── cam.py                    # 相机测试
├── zongkong.py               # 总控脚本: 顺序运行多个子任务
│
├── wyx/                      # 导航与定位模块
│   ├── position_utils.py     #   状态估计位置追踪 (卡尔曼融合, 有漂移)
│   ├── ground_truth_utils.py #   真值位置追踪 (仿真器, 无误差, 推荐)
│   ├── go_to_goal.py         #   目标点导航
│   ├── nav_path.py           #   路径点导航
│   └── turn_angle.py         #   精确转向
│
├── test/                     # 步态与动作测试
│   ├── test_trot_fast.py     #   快速对角小跑
│   ├── test_bound.py         #   跳跃
│   ├── test_pronk.py         #   四腿蹦跳
│   ├── test_ballet.py        #   芭蕾舞
│   ├── test_low_stance.py    #   低姿态
│   └── ...                   #   更多步态测试
│
├── docs/                     # 参考文档
│   ├── cyberdog_loco_cn.md   #   运控二次开发接口文档 (完整)
│   └── loco_hl_example/      #   高层接口示例 (自定义步态, 有序动作等)
│
├── 初赛/                      # 初赛脚本 (回路/S弯/总控)
├── requirements.txt          # Python依赖
└── .gitignore
```

## 依赖安装

```bash
# Python 依赖
pip install lcm numpy opencv-python

# ROS2 Humble (需先安装)
# LCM 类型生成 (如需自己编译)
cd <cyberdog_sim>/src/cyberdog_locomotion/common/lcm_type/lcm
lcm-gen -p robot_control_cmd.lcm   # 生成 robot_control_cmd_lcmt.py
lcm-gen -p robot_control_response.lcm
```

## 快速开始

```bash
# 1. 启动仿真器 (确保机器人模型/控制器已启动)

# 2. 运行竞赛任务
python3 doge_step1.py

# 3. 或运行总控 (顺序执行多个脚本)
python3 zongkong.py

# 4. 测试基础运动
python3 test/test_trot_fast.py
```

## 核心模块用法

### doge_base.py — 基础运动库

```python
from doge_base import DogeBase, stand_up, robot_control_cmd_lcmt

robot = DogeBase()
stand_up(robot.lcm_ctrl, robot_control_cmd_lcmt())  # 站立
robot.walk_forward_distance(2.0)    # 前进2米
robot.turn_left(90)                 # 左转90度
robot.strafe_right(0.5)             # 右横移0.5米
robot.stop()
robot.shutdown()
```

### motion_truth.py — 精确闭环控制 (推荐)

```python
from motion_truth import MotionTruth

mt = MotionTruth()
mt.start()
mt.forward(2.0)           # 精确前进2m (基于真值反馈)
mt.turn_left(90)          # 精确左转90°
mt.go_to(3.0, 4.0)       # 导航到目标点
mt.quit()
```

### eight_neighbor_tracker.py — 视觉循迹

```python
from eight_neighbor_tracker import EightNeighborTracker

tracker = EightNeighborTracker()
result = tracker.process_frame(bgr_image)
print(result['steer'])        # 转向量 [-0.25, 0.25]
print(result['line_type'])    # solid / dashed / lost
print(result['confidence'])   # 检测置信度
```

### wyx/ — 位置追踪

```python
from ground_truth_utils import GroundTruthTracker  # 仿真真值版 (推荐)

tracker = GroundTruthTracker()
tracker.start()
x, y, z = tracker.get_position()
yaw = tracker.get_yaw_deg()
tracker.stop()
```

## 运动模式对照表

| mode | 动作 | gait_id | 说明 |
|------|------|---------|------|
| 7 | PureDamper | 0 | 卸力趴下 |
| 11 | Locomotion | 3/10/26/27 | 速度行走控制 |
| 12 | RecoveryStand | 0 | 起身站立 |
| 21 | PositionInterpolation | 0/5 | 位置插值控制 |
| 62 | ShakeHand | 2 | 握手 |
| 64 | TwolegStand | 0 | 双腿站立 |

常用 gait_id: `3`=中速对角小跑, `10`=快速对角小跑, `26`=自变频, `27`=慢速小跑

## 坐标系

- **机体坐标**: X=前方, Y=左侧, Z=上方 (右手系)
- **关节**: 每条腿3关节 — 侧摆髋 → 前摆髋 → 膝关节
- **偏航角**: 左转为正

## 参考文档

- [铁蛋运动控制二次开发接口文档](https://miroboticslab.github.io/blogs/#/cn/cyberdog_loco_cn)
- [LCM 官方文档](https://lcm-proj.github.io/)
