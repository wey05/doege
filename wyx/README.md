# 机器狗位置监控工具

实时监控机器狗的位置坐标和朝向方向。

## 文件说明

### 状态估计器数据（有累积误差）
- `monitor_position.py` - 实时监控显示脚本
- `position_utils.py` - 位置追踪工具库（可作为头文件导入）
- `example_position.py` - 使用示例

### 仿真真实数据（无估计误差）
- `monitor_ground_truth.py` - 仿真真实数据监控脚本
- `ground_truth_utils.py` - 真实数据追踪工具库（可作为头文件导入）
- `example_ground_truth.py` - 使用示例

## 使用方法

### 方法 1: 使用状态估计器数据

```bash
# 实时监控显示
python3 monitor_position.py

# 运行示例
python3 example_position.py
```

**特点**: 使用卡尔曼滤波融合 IMU 和腿部运动学，有累积漂移误差

### 方法 2: 使用仿真真实数据（推荐）

```bash
# 实时监控显示
python3 monitor_ground_truth.py

# 运行示例
python3 example_ground_truth.py
```

**特点**: 直接读取仿真器 ground truth 数据，无估计误差

## 作为库使用

### 状态估计器版本

```python
from position_utils import PositionTracker

tracker = PositionTracker()
tracker.start()
time.sleep(1.0)

x, y, z = tracker.get_position()
yaw_deg = tracker.get_yaw_deg()

tracker.stop()
```

### 仿真真实数据版本（推荐）

```python
from ground_truth_utils import GroundTruthTracker

tracker = GroundTruthTracker()
tracker.start()
time.sleep(1.0)

x, y, z = tracker.get_position()
yaw_deg = tracker.get_yaw_deg()

tracker.stop()
```

### 使用便捷函数

```python
# 状态估计器版本
from position_utils import get_position, get_yaw_deg

# 仿真真实数据版本（推荐）
from ground_truth_utils import get_position, get_yaw_deg
```

## LCM 通信参数

### 状态估计器数据
- **多播地址**: `udpm://239.255.76.67:7669`
- **订阅通道**: `state_estimator`
- **消息类型**: `state_estimator_lcmt`
- **数据来源**: 卡尔曼滤波估计值（有累积误差）

### 仿真真实数据
- **多播地址**: `udpm://239.255.76.67:7669`
- **订阅通道**: `simulator_state`
- **消息类型**: `simulator_lcmt`
- **数据来源**: 仿真器 ground truth（无估计误差）

## 数据说明

### 位置 (p)
- X: 前进方向（正前方为正）
- Y: 左右方向（正左方为正）
- Z: 高度（正上方为正）

### 朝向 (rpy)
- Roll: 横滚角（向右倾斜为正）
- Pitch: 俯仰角（抬头为正）
- Yaw: 偏航角（向左转为正）

### 四元数 (quat)
- [w, x, y, z]: 表示三维旋转
- w: 实部（cos(θ/2)）
- x, y, z: 虚部（sin(θ/2) × 旋转轴）

### 速度
- velocity_world: 世界坐标系速度
- velocity_body: 机体坐标系速度

## 依赖

- lcm: `pip install lcm`
- Python 3.6+

## 注意事项

1. 确保仿真器正在运行并发布数据
2. 需要有 LCM 多播权限
3. 状态估计器数据会随时间漂移，仿真真实数据不会
4. 建议使用仿真真实数据进行调试和验证