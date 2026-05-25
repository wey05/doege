<div align="center">

# 🐕 国防科技大学 — doege 战队

### T202690002999613

![Python](https://img.shields.io/badge/Python-3.8+-3776AB?style=for-the-badge&logo=python&logoColor=white)
![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white)
![LCM](https://img.shields.io/badge/LCM-1.5-4A90D9?style=for-the-badge)
![OpenCV](https://img.shields.io/badge/OpenCV-4.x-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white)

</div>

---

## 📋 队伍信息

| 项目 | 内容 |
|------|------|
| **高校** | 国防科技大学 |
| **队伍名称** | doege |
| **队伍 ID** | T202690002999613 |
| **机器人平台** | CyberDog 2（铁蛋 2） |

---

## 🎯 赛道流程

```
  ┌──────────────┐      ┌──────────────┐      ┌──────────────┐      ┌──────────────┐      ┌──────────────┐
  │    阶段 1    │      │    阶段 2    │      │    阶段 3    │      │    阶段 4    │      │    阶段 5    │
  │              │      │              │      │              │      │              │      │              │
  │  导航至      │ ───→ │  鱼眼 S 弯   │ ───→ │  障碍物      │ ───→ │  独木桥      │ ───→ │  最后冲刺    │
  │  S 弯起点    │      │  循迹        │      │  匍匐 + 跳跃  │      │              │      │  + 跳跃      │
  │              │      │              │      │              │      │              │      │              │
  └──────┬───────┘      └──────┬───────┘      └──────┬───────┘      └──────┬───────┘      └──────┬───────┘
         │                     │                     │                     │                     │
         ▼                     ▼                     ▼                     ▼                     ▼
    nav_path.py       doge_step3_fish2.py       nav_path4.py      doge_step5_modify2.py      nav_path6.py
```

---

## 📁 代码结构

```
.
├── doge_base.py              # 基础代码
├── motion_list.py            # 运动列表代码
├── eight_neighbor_tracker.py # 八邻域跟踪器
├── lyy/                      # lyy 同学工作目录
├── wyx/                      # wyx 同学工作目录
├── syf/                      # syf 同学工作目录
├── grq/                      # grq 同学工作目录
├── test/                     # 测试目录
└── docs/                     # 参考文档
```

---

## 🚀 快速开始

```bash
source /opt/ros/galactic/setup.bash
python3 lyy/run_all.py
```

---

## 📂 文档与视频

> 设计文档、技术报告、演示视频请查看百度网盘
>
> 🔗 https://pan.baidu.com/s/1Cu_m40aYNcb6lKl1OxlJVA?pwd=2026 &nbsp;&nbsp;（提取码：**2026**）
