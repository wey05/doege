# CyberDog 运动控制二次开发经验教训文档

> 基于 `motion_list.py` 开发全过程积累的踩坑记录，供后续开发检阅。
>
> 参考文档: https://miroboticslab.github.io/blogs/#/cn/cyberdog_loco_cn
> 源码定义: `control_flags_release.hpp`

---

## 1. LCM 通信

### 1.1 正确的 LCM 地址和通道

| 方向 | URL | Channel | 说明 |
|------|-----|---------|------|
| 发送 | `udpm://239.255.76.67:7671?ttl=255` | `robot_control_cmd` | 发送控制指令 |
| 接收 | `udpm://239.255.76.67:7670?ttl=255` | `robot_control_response` | 接收状态反馈，50Hz |

**常见错误**: `doge_base.py` 使用 7667 端口 + channel `motion_control_cmd`，这是非标准的部署配置，**不要参考**。

### 1.2 心跳发送机制

```python
def _send_publish(self):
    while self.runing:
        self.send_lock.acquire()
        if self.delay_cnt > 20:
            self.lc_s.publish("robot_control_cmd", self.cmd_msg.encode())
            self.delay_cnt = 0
        self.delay_cnt += 1
        self.send_lock.release()
        time.sleep(0.005)
```

- 心跳频率: 5ms * 21 ≈ 10Hz
- 超时保护: LCM 命令 500ms 没有收到新帧则触发趴下保护
- `Send_cmd` 将 `delay_cnt` 设为 50，让下一帧尽快发出

### 1.3 LCM 数据类型文件路径

```python
sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')
from robot_control_cmd_lcmt import robot_control_cmd_lcmt
from robot_control_response_lcmt import robot_control_response_lcmt
```

---

## 2. robot_control_cmd_lcmt 结构体字段详解

### 2.1 字段速查

| 字段 | 类型 | 说明 |
|------|------|------|
| `mode` | int8_t | 运控模式，见控制模式表 |
| `gait_id` | int8_t | 模式下的子动作，见 ID 表 |
| `contact` | int8_t | 低四位控制哪条腿抬起，默认 0x0F (四腿着地) |
| `life_count` | **int8_t** | 心跳计数 (-128~127)，增1表示新命令 |
| `vel_des[3]` | float | x前进 y侧移 (max 1.6) yaw转向 (max 2.5) m/s |
| `rpy_des[3]` | float | roll pitch yaw (yaw max 0.45) rad |
| `pos_des[3]` | float | 含义因 mode 而异，见 2.2 节 |
| `acc_des[6]` | float | 力控跳跃 (mode=22) 加速度 |
| `ctrl_point[3]` | float | mode=21 时俯仰角控制中心点 |
| `foot_pose[6]` | float | mode=21 时抬起腿足端坐标偏移 |
| `step_height[2]` | float | 行走抬腿高度 0~0.06m |
| `value` | int32_t | 位标志，bit0=舞蹈MPC轨迹，bit1=步态垂直模式 |
| `duration` | int32_t | 命令执行时间 ms，0=持续直到新指令 |

### 2.2 pos_des 含义因 mode 而异 (关键!)

| mode | gait_id | pos_des 含义 |
|------|---------|-------------|
| 11 (LOCOMOTION) | 任意步态 | `pos_des[2]` = 身体质心距地面绝对高度 (0.1~0.32m) |
| 21 (POSE_CTRL) | **0** | **质心位置偏移量** (右手坐标系: 前x+, 左y+, 上z+)，不是绝对高度 |
| 21 (POSE_CTRL) | **5** (AMBLE) | `pos_des[2]` = 身体高度 (同文档示例: pos_des=[0,0,0.22]) |

> **这引发了 head_up 失败的 bug**：之前在 mode=21/gait_id=0 下发送 `pos_des=[0,0,0.25]`，意味着 z 偏移 0.25m，导致重心失控触发保护。

### 2.3 contact 字段

```
0x0F = 0b1111 = 四腿着地 (默认)
0b1110 = 抬右前腿 (FR抬起)
0b1101 = 抬左前腿 (FL抬起)
0b1011 = 抬右后腿 (RR抬起)
0b0111 = 抬左后腿 (RL抬起)
```

仅在 mode=21 (POSE_CTRL) 下有效，用于握手等单腿抬起动作。

### 2.4 duration 语义

| 值 | 含义 |
|----|------|
| **0** | 持续执行直到新指令更新。用于行走类指令、恢复站立等实际执行时间不定类动作。**更高优先级**，会覆盖先前任务类动作序列。 |
| **>0** | 指定动作在命令序列栈中停留时间。用于增量位置控制、开环序列控制 (如舞蹈)。 |

---

## 3. life_count 的 int8_t 陷阱

### 3.1 问题

`life_count` 是 **int8_t** (-128~127)，不是 uint8_t (0~255)。

```c
// lcm_type/robot_control_cmd_lcmt.py 生成的定义
int8_t life_count;
```

### 3.2 表现

当 life_count 从 127 递增到 128 时，Python int 变成 128，**但 LCM 编码时被截断为 int8_t 的 -128**。运控板收到的字节和上一帧的 127 不视为"递增"（127 → -128 不是递增），**导致命令被忽略**。

### 3.3 修复

在心跳线程中手动做 int8_t 包裹：

```python
def _send_publish(self):
    while self.runing:
        self.send_lock.acquire()
        if self.delay_cnt > 20:
            self.cmd_msg.life_count = (self.cmd_msg.life_count + 1) % 256
            if self.cmd_msg.life_count > 127:
                self.cmd_msg.life_count -= 256  # 转为 int8_t 负值表示
            self.lc_s.publish("robot_control_cmd", self.cmd_msg.encode())
            self.delay_cnt = 0
        self.delay_cnt += 1
        self.send_lock.release()
        time.sleep(0.005)
```

**必须在心跳线程中包裹**，不能只在 `Send_cmd` 里包裹，因为心跳线程也在递增 life_count。

---

## 4. 状态反馈与 Wait_finish 机制

### 4.1 反馈数据结构

```python
# robot_control_response_lcmt
mode               # 运控当前实际模式
gait_id            # 当前实际子动作
contact            # 估计的四腿触地状态
order_process_bar  # 动作执行进度条，百分制 (1 == 1%)，行走时总是 100
switch_status      # 切换新命令时的响应状态
ori_error          # true = 倾角超安全范围，会触发高阻尼保护
footpos_error      # 低12位 = 各腿超出工作空间报错
motor_error[12]    # 12个关节电机的警告/错误状态
```

### 4.2 order_process_bar 与 Wait_finish

```python
def _msg_handler(self, channel, data):
    self.rec_msg = robot_control_response_lcmt().decode(data)
    if self.rec_msg.order_process_bar >= 95:  # 进度 >= 95% 才算完成
        self.mode_ok = self.rec_msg.mode
        self.gait_ok = self.rec_msg.gait_id    # 必须更新 gait_ok!
    else:
        self.mode_ok = 0
```

**关键坑**: 官方示例代码的 `_msg_handler` **没有设置 `gait_ok`**，导致 `gait_ok` 永远为初始值 0。这对 `gait_id=0` 的动作（如 stand_up, lie_down, head_up）恰好能工作，但对其他 `gait_id` 的 `Wait_finish` 会**永远等不到**。

**必须修复**: 在 `order_process_bar >= 95` 时同时更新 `self.gait_ok = self.rec_msg.gait_id`。

### 4.3 switch_status 状态

| 值 | 名称 | 含义 |
|----|------|------|
| 0 | Done | 切换成功 |
| 1 | TRANSITIONING | 转换中，上一动作未完成且不可打断 |
| 2 | ESTOP | 急停，无动力保护模式 |
| 3 | EDAMP | 高阻尼保护模式，低电量或行走失稳时进入 |
| 4 | LIFTED | 机器人被提起 |
| 5 | BAN_TRANS | 模式切换无法执行 |
| 6 | OVER_HEAT | 空翻电机过温预警 (74°C) |
| 7 | LOW_BAT | 空翻低电量预警 |

**重要**: 出现 2 或 3 状态后，**只允许恢复站立 (mode=12)**，禁止其他模式请求。

---

## 5. 横移方向反了 (strafe_right 的 bug)

### 5.1 问题

```python
# 错误实现
def strafe_right(self, distance_m, speed=0.15, gait_id=GaitId.TROT_MEDIUM):
    self.strafe_left(-distance_m, speed, gait_id)  # 传入负距离

def strafe_left(self, distance_m, speed=0.15, gait_id=GaitId.TROT_MEDIUM):
    duration = abs(distance_m) / speed  # ← 取绝对值!
    while time.time() - t0 < duration:
        self.move(gait_id, vy=speed)    # ← vy 永远是正 speed
```

`strafe_left` 使用 `abs(distance_m)`，不管输入正负，`vy` 始终为正 speed，所以 `strafe_right` 仍然向左移动。

### 5.2 正确实现

```python
def strafe_right(self, distance_m, speed=0.15, gait_id=GaitId.TROT_MEDIUM):
    speed = min(speed, self.VEL_MAX_XY)
    duration = abs(distance_m) / speed
    t0 = time.time()
    while time.time() - t0 < duration:
        self.move(gait_id, vy=-speed)  # 直接发送负 vy
        time.sleep(0.05)
    self.stop()
```

---

## 6. 抬头 (head_up) 失败的根本原因

### 6.1 表象

调用 `head_up` 后机器人没有抬头，反而进入保护模式趴下。

### 6.2 根因分析

**文档示例 (正确的做法):**

```python
msg.mode = 21           # POSE_CTRL
msg.gait_id = 0
msg.rpy_des = [0, 0.3, 0]   # pitch=0.3 抬头
msg.duration = 500
msg.life_count += 1
Ctrl.Send_cmd(msg)
time.sleep(0.5)
# ★ 没有设置 pos_des, 没有设置 contact
```

**我们之前的错误实现:**

```python
self.msg.mode = 21
self.msg.gait_id = 0
self.msg.rpy_des = [0.0, pitch, 0.0]
self.msg.pos_des = [0.0, 0.0, 0.25]   # ★ 错误! mode=21/gait_id=0 下 pos_des 是偏移量!
self.msg.duration = 500
self.msg.contact = 0x0F               # ★ 虽然 contact=0x0F 正确，但多余
```

### 6.3 要点

- **mode=21/gait_id=0 下 `pos_des` = 质心位置偏移量，不是绝对高度**
- 发送 `pos_des[2]=0.25` 意味着 z 方向偏移 0.25m，重心失控触发保护
- **不需要设置 `pos_des`**，文档示例中就没有

### 6.4 设置身体高度 ≠ gait_id=0

文档设置身体高度用的是 **gait_id=5 (AMBLE)**：

```python
msg.mode = 21
msg.gait_id = 5
msg.rpy_des = [0, 0, 0]
msg.pos_des = [0, 0, 0.22]   # gait_id=5 下 pos_des[2] = 身体高度
msg.duration = 400
```

---

## 7. 步态/模式 ID 的两套体系

### 7.1 C++ enum (control_flags_release.hpp)

`GaitId` enum: 数值 1~112，包含 PROK=2, TROT_MEDIUM=3, WALK=6, BOUND=7, TROT_FAST=10 等。

`MotionId` enum: mode=62 下的子动作，如 STRETCH=6, BALLET=11 等。

`JumpId` enum: mode=16 下的子动作，如 X_POS_60=1 等。

### 7.2 LCM_PATTERN enum (同一个 .hpp 文件)

```c
LCM_GAIT_TROT_MEDIUM = 7
LCM_GAIT_PRONK        = 11
LCM_GAIT_BOUND        = 15
LCM_GAIT_PACE         = 16
LCM_GAIT_STAND        = 19
LCM_GAIT_TROT_24_16   = 20
```

这套数值 **和 GaitId enum 完全不同**！`LCM_GAIT_PRONK=11` 对应的是文档中提到的一种设计模式代号，和实际的 `GaitId.PRONK=2` 是两回事。

**实际开发中使用 GaitId enum 的值** (1~112)。

---

## 8. Walk/Move 的距离行走实现要点

### 8.1 正确的循环控制

```python
def walk_forward(self, distance_m, speed=0.3, gait_id=GaitId.TROT_MEDIUM):
    speed = min(speed, self.VEL_MAX_XY)
    duration = abs(distance_m) / speed
    sign = 1 if distance_m >= 0 else -1
    t0 = time.time()
    while time.time() - t0 < duration:
        self.move(gait_id, vx=sign * speed)  # 不能用 duration 参数!
        time.sleep(0.05)                      # move 后用 sleep 给控制周期
    self.stop()                                # 停止发送零速度
```

**踩过的坑**:
- 不能一次发送 `move(duration=total_ms)`，因为 duration>0 是定时任务模式，会和后续命令冲突
- move 是**非阻塞**的，`duration=0` 表示"持续直到新指令"
- stop() 发送 mode=11 + zero velocity，让机器人停稳

---

## 9. 长时间动作 (芭蕾等) 的正确处理

```python
def ballet(self):
    self._do_motion(MotionId.BALLET)

def _do_motion(self, motion_id, blocking=True):
    self.msg.mode = MotionMode.MOTION
    self.msg.gait_id = motion_id
    self.msg.life_count += 1
    self.ctrl.Send_cmd(self.msg)
    if blocking:
        self.ctrl.Wait_finish_blocking(MotionMode.MOTION, motion_id)
```

**使用 `Wait_finish_blocking`** (无限超时)，不要用普通的 `Wait_finish`。

这类动作一次下发后会自己执行到底，**不需要持续发送**，心跳线程会自动维持 LCM 心跳连接。动作完成后 `order_process_bar >= 95`，`Wait_finish_blocking` 检测到返回。

---

## 10. 参数范围速查

| 参数 | 最小值 | 最大值 | 说明 |
|------|--------|--------|------|
| `vel_des[0]` (vx) | -1.6 | 1.6 | 前进/后退速度 m/s |
| `vel_des[1]` (vy) | -1.6 | 1.6 | 左/右侧移速度 m/s |
| `vel_des[2]` (wz) | -2.5 | 2.5 | 转向角速度 rad/s |
| `pos_des[2]` (z) | 0.1 | 0.32 | 身体高度 m |
| `step_height` | 0 | 0.06 | 抬腿高度 m (文档: 0~0.06, 注释上限 0.08) |
| `rpy_des[2]` (yaw) | - | 0.45 | rpy 中的 yaw 限制 |
| `duration` | 2ms | - | 最小执行单元 |

---

## 11. 常见错误码速查

### footpos_error (低12位)

| 位 | 含义 |
|----|------|
| bit0 | 右前腿前后超限 |
| bit1 | 右前腿左右超限 |
| bit2 | 右前腿上下超限 |
| bit3 | 左前腿前后超限 |
| ... | ... 按 FR → FL → RR → RL 依次排列 |
| bit11 | 左后腿上下超限 |

行走步态下触发 footpos_error → 进入高阻尼保护 → 缓慢趴下 → 3秒后急停 → 仅恢复站立可退出。

### motor_error (32位)

| 位 | 含义 |
|----|------|
| bit0 | 电机掉线 |
| bit1 | 线圈过温 (87°C) |
| bit2 | 驱动芯片故障 |
| bit3 | 低压故障 |
| bit4 | 高压故障 |
| bit5~6 | B/C相过流 |
| bit8 | 编码器未标定 |
| bit9~16 | 过载故障 |
| bit17 | A相过流 |
| bit24 | 线圈温度高 (82°C) |
| bit30~31 | 00=REST 01=CALIBRATION 02=MOTOR 03=BRAKE |

**电机出错后的保护策略**: 高阻尼趴下 → 3秒后急停无动力 → 满足清错条件后自动清错。清错前不响应外部命令。

---

## 12. 结构体字段残留问题

LCM 消息对象的字段在 `Send_cmd` 后由心跳线程持续发送，之前设置的字段值会**残留**到后续命令中。例如:

1. `move()` 中设置了 `pos_des = [0, 0, height]`
2. 后续 `head_up` 没有重新设置 `pos_des`，心跳会持续发送上次的 `pos_des`
3. 运控板收到 mode=21 + 旧 pos_des → 行为异常

**防护措施**:
- 每个动作方法**显式设置**需要用到的所有字段
- `stop()` 方法只设置 `mode`、`vel_des`、`life_count`，其他字段沿用

---

## 13. 开发/测试流程

### 13.1 独立测试脚本模式

每个新步态/动作先写独立测试脚本 (`test/test_xxx.py`)，验证通过后再集成到 `motion_list.py`。

### 13.2 综合测试

`test/test_full.py` 包含 15 个阶段的综合性测试:
1. 初始化 → 2. 站立 → 3~10. 各类行走 → 11. 距离行走 → 12. 姿态控制 → 13. 预设动作 → 14. 跳跃 → 15. 趴下

### 13.3 安全退出

```python
except KeyboardInterrupt:
    motion.lie_down()   # 安全趴下
finally:
    motion.quit()       # 清理线程
```

---

## 14. 文档资源路径

| 资源 | 路径 |
|------|------|
| 官方中文文档 | `docs/cyberdog_loco_cn.md` |
| 模式/ID 源码定义 | `/home/cyberdog_sim/src/cyberdog_locomotion/common/include/control_flags_release.hpp` |
| LCM 消息类型 | `/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm/robot_control_cmd_lcmt.py` |
| 状态反馈类型 | 同上目录 `robot_control_response_lcmt.py` |
| motion_list 库 | `motion_list.py` |
| 综合测试 | `test/test_full.py` |

---

## 15. 自定义低姿步态踩坑全记录 (mode=62 vs mode=11)

### 15.1 背景: 两类步态执行路径的本质区别

CyberDog 有两套步态执行体系:

| 特性 | mode=11 (LOCOMOTION) | mode=62 (自定义步态) |
|------|---------------------|---------------------|
| **机制** | 周期步态, controller 内部实时循环计算 | 任务型, 通过 Usergait_List 序列执行 |
| **步态定义** | 内置 gait_id (3=TROT, 6=WALK...) | 自定义 Gait_Def + Gait_Params 文件 |
| **持续时间** | duration=0 → 无限, 直到新指令 | 受参数步总时长 + Usergait_List step duration 双重限制 |
| **适用场景** | 连续行走、奔跑 | 舞蹈、太空步、低姿匍匐等需要自定义足端轨迹的动作 |
| **恢复站立** | 直接 mode=12 即可中断 | mode=12 可能无法中断, 需依赖 Usergait_List 内置步骤 |

**自定义步态适合低姿匍匐的原因**: 只有自定义步态可以通过 Gait_Def (接触时序) + Gait_Params (落足点、身体轨迹) 精确定义腿的弯曲程度和运动模式。mode=11 仅靠 `pos_des[2]` 降高度 + `rpy` 前倾并**不能**达到真正低姿。

### 15.2 核心问题: 为什么自定义低姿只能持续一会儿

#### 参数步总时长的"隐形天花板"

```
Gait_Params_low_stance.toml: 10 个 step × 360ms = 3600ms 总参数时长
Gait_Def_low_stance.toml:    20 个 section × 6×30ms = 3600ms

controller 检测到"总时间"到达后 → 判定执行完成 → 进入站立状态
```

**关键认知**: 即使把 `robot_control_cmd` 的 `duration` 设为 0 (表示持续), 也改变不了参数步自己的总时长限制。controller 是否退出步态由参数步总耗时决定, 不是由外部的 `duration` 字段决定。

#### Usergait_List 的 step duration 是第二道锁

```toml
# Usergait_List_low_stance.toml
[[step]]
mode = 62
gait_id = 110
duration = 7200   # ← 这个到期后 controller 自动切到下一步
```

即使 Usergait_List 的 duration 改为 0 或极大值, 参数步跑完也会触发"完成"。

### 15.3 三种失败方案及其根因

#### 方案 A (失败): mode=62 + duration=0, 跳过 Usergait_List

发完步态文件后直接发 mode=62 + gait_id=110 + duration=0。

**结果**: 仍只跑一小段。

**根因**: 参数步总时长 3600ms 才是真正的限制, 外部 duration=0 改不了这个。

#### 方案 B (部分成功): mode=11 + gait_id=110, 周期步态

发完步态文件后用 mode=11 + gait_id=110 尝试当周期步态跑。

**结果**: 能跑一段, 但最后头朝前栽倒。

**根因**: 
- mode=11 确实能加载自定义步态并执行
- 但 mode=11 没有 mode=62 那种"执行完成→自动进入站立"的过渡逻辑
- 步态终止时身体仍处于低姿 + 前倾状态 → 失控栽倒
- 后续想发 mode=12 恢复, 但 mode=12 无法中断 mode=11 + 自定义 gait_id 的执行

#### 方案 C (失败): 只改 Usergait_List duration 为 0

**结果**: 和原来一样, 只能跑一小段。

**根因**: 同上, 参数步总时长是真正的限制。

### 15.4 最终成功方案: 动态扩展 Gait_Params + Gait_Def

#### 核心思路

不改执行逻辑, 而是在**发送前根据目标时长将参数步和步态定义成倍扩展**。

**关键数值关系**:
```
1 轮 Gait_Def 循环 = 4 sections × 6 units × 30ms = 720ms
1 对 Gait_Params 步 = 2 steps × 360ms = 720ms

目标时长 T 秒 → 需要 ceil(T×1000/720) 轮循环
```

**示例**: 30 秒 → ceil(30000/720) = 42 轮
- Gait_Params: 42×2 = 84 个参数步 (A/B 交替)
- Gait_Def: 42×4 = 168 个 section
- 总参数时长: 30240ms (controller 不会提前退出)

#### 实现代码 (`test_low_stance_expand.py`)

```python
MS_PER_CYCLE = 720  # 一轮循环 720ms

def expand_gait_files(duration_s):
    cycles = math.ceil(int(duration_s * 1000) / MS_PER_CYCLE)
    total_ms = cycles * MS_PER_CYCLE

    # 读取模板的两个参数步 (A 型 + B 型交替)
    param_a = params_tpl['step'][0]  # FR+RL 对角
    param_b = params_tpl['step'][1]  # FL+RR 对角

    # 读取模板的一轮 Gait_Def 循环 (4 sections)
    cycle_sections = def_tpl['section'][0:4]

    # 成倍扩展
    expanded_params = [param_a, param_b] * cycles
    expanded_def = cycle_sections * cycles

    return expanded_files, total_ms
```

**参数步 A/B 两种模式必须成对**:
```
A 型: step_height = [0.025, 0.01, 0.01, 0.025]   FR+RL 高抬腿
B 型: step_height = [0.01, 0.025, 0.025, 0.01]   FL+RR 高抬腿
```

### 15.5 恢复站立的致命陷阱

#### LCM 500ms 超时

```
文档 line 97: "超时500ms触发趴下保护"
```

心跳停了之后, **任何超过 500ms 的无命令空档都会触发 PureDamper (mode=7)**, 机器人趴下。
一旦进入 mode=7, 后续 mode=12 命令可能失效或行为异常。

#### 经典错误流程 (导致恢复失败)

```
send_expanded_gait():
  心跳 mode=62 × 75 次 (15s)
  返回                ← 心跳线程不再发任何命令!

main():
  time.sleep(1.0)      ← 1 秒无 LCM 命令 → 500ms 超时! 触发趴下保护!
  发 mode=12 尝试站立   ← 此时机器人已进入保安状态, 命令无效
  Wait_finish(12, 0)   ← 永远等不到
```

**教训**: 心跳一旦开始就**永远不要停**, 如果必须换 mode 要无缝切换 (两段心跳)。

#### Usergait_List 必须包含恢复站立步骤

```
错误: 只发 2 步
  step 1: mode=12 (站起)
  step 2: mode=62 (步态)

  → step 2 结束后 controller 没有下一步可切, 卡住

正确: 发 3 步
  step 1: mode=12, dur=5000   (初始站立)
  step 2: mode=62, dur=total_ms (低姿步态)
  step 3: mode=12, dur=5000   (自动恢复站立)
```

### 15.6 两段心跳模式 (最终方案的关键)

```
Phase 1: mode=62 心跳, 精确跑 total_ms 毫秒
  ↓ (controller 自动切到 Usergait_List step 3: mode=12)
Phase 2: mode=12 心跳, 持续发直到 robot 站稳
  ↓
main() 收尾: 趴下
```

**为什么必须两段**:

| 阶段 | 目的 | 缺了会怎样 |
|------|------|-----------|
| Phase 1 (mode=62) | 维持步态运行, 防 500ms 超时 | LCM 超时 → 机器人趴下 |
| Phase 2 (mode=12) | 维持站立过渡, 防 500ms 超时, 与 Usergait_List step 3 一致 | LCM 超时 → 趴下; 或 mode=62 心跳持续覆盖 step 3 |
| Phase 1→2 无缝切换 | 不能有 >500ms 间隔 | 空档 → 超时 → 趴下 |

**Phase 2 心跳发 mode=12 和 Usergait_List step 3 的 mode=12 不冲突**: controller 正在执行 step 3 (mode=12 站立), Phase 2 心跳也发 mode=12, 字段一致, 不会重复入栈 (life_count 相同被忽略), 仅用于维持 LCM 连接。

### 15.7 不要手动发 mode=12 试图"强插"

**错误做法**: 
```python
# send_expanded_gait 返回后
time.sleep(1.0)        # 致命空档!
msg.mode = 12
msg.duration = 0       # 试图覆盖
Ctrl.Send_cmd(msg)
```

**为什么失败**:
- `sleep(1.0)` 先触发了 500ms 超时
- 即使去掉 sleep, mode=12 对 mode=62 (Usergait_List 执行中) 的覆盖不一定生效
- 文档说 duration=0 "覆盖先前任务类动作序列", 但实际测试中 mode=12 对 Usergait_List 的覆盖不稳定

**正确做法**: 把 mode=12 直接编入 Usergait_List 的 step 3, 让 controller 自己过渡。

### 15.8 时序图 (15s 低姿完整流程)

```
t=0         main: mode=12, 站起
            Wait_finish(12,0)
t≈5s        send_expanded_gait 开始
            发送 Gait_Def + Gait_Params 文件
            发送 Usergait_List step 1: mode=12, dur=5000
            发送 Usergait_List step 2: mode=62, dur=15120, gait_id=110
            发送 Usergait_List step 3: mode=12, dur=5000
            ┌─ Phase 1 心跳: mode=62, × 75 次 (total_ms=15120) ─┐
t≈5s 到      │  机器人低姿匍匐前进中                                │
t≈20.12s    └─ Phase 1 结束 ──────────────────────────────────────┘
            controller: 参数步跑完, 切到 Usergait_List step 3
            ┌─ Phase 2 心跳: mode=12, × ~15 次 ─┐
            │  Wait_finish(12,0)                 │
t≈25s       └─ 站稳 ─────────────────────────────┘
t≈25s       main: mode=7, 趴下
            Wait_finish(7,0) → 完成
```

### 15.9 关键经验总结

| # | 经验 | 来源 |
|---|------|------|
| 1 | **参数步总时长是自定义步态的真正"寿命"**, 不是外部 duration | 方案 A/C 失败的核心原因 |
| 2 | **mode=11+gait_id=110 能跑但没有安全过渡**, 会栽倒 | 方案 B 的教训 |
| 3 | **发完心跳 → 中间 sleep → 发 mode=12 必死** | LCM 500ms 超时 |
| 4 | **心跳永远不要停**, 换 mode 用两段无缝衔接 | 两段心跳的必要性 |
| 5 | **Usergait_List 必须包含完整的起→动→收三步** | 不能指望外部 mode=12 强插 |
| 6 | **步态文件扩展时 A/B 模式必须成对**, 保持 legs 对称交替 | 参数生成正确性 |

### 15.10 相关文件

| 文件 | 说明 |
|------|------|
| `docs/loco_hl_example/customized_gait_low_stance/Gait_Def_low_stance.toml` | 低姿步态定义 (接触时序模板) |
| `docs/loco_hl_example/customized_gait_low_stance/Gait_Params_low_stance.toml` | 低姿步态参数 (落足点/身体轨迹模板) |
| `docs/loco_hl_example/customized_gait_low_stance/Usergait_List_low_stance.toml` | 执行序列 (原始 duration=7200) |
| `test/test_low_stance.py` | 原始测试 (mode=62, 只能跑 7.2s) |
| `test/test_low_stance_v2.py` | 方案 A/B/C 对比测试 |
| `test/test_low_stance_expand.py` | **最终方案 D**: 动态扩展, 成功 |


## 附录: 代码审查检查清单

在合并 motion_list 相关代码前，逐项检查:

- [ ] `life_count` 在心跳线程中做了 int8_t 包裹
- [ ] `_msg_handler` 同时更新了 `mode_ok` 和 `gait_ok`
- [ ] `strafe_right` 直接发送 `vy=-speed`，不通过 `strafe_left` 间接调用
- [ ] `head_up`/`head_down` 使用 `mode=21/gait_id=0`，**不设置 `pos_des`**
- [ ] `set_height` 在 `mode=21/gait_id=5` 下使用 `pos_des`
- [ ] 每个动作方法显式设置所有相关字段，避免字段残留
- [ ] 行走类发 `duration=0`，`move` 循环用 `time.sleep` 控制节奏
- [ ] 长时间动作使用 `Wait_finish_blocking` (无超时)
- [ ] 参数做了 clamp (vel_des、pos_des[2]、step_height、rpy)
- [ ] 异常退出时调用 `lie_down()` + `quit()`
