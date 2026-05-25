<div align="center">

<img src="./doege_logo.svg" width="350" alt="DOEGE CyberDog Squad Logo" />

# 国防科技大学 — doege 战队

**🏆 参赛编号：T202690002999613 | 🤖 机器人平台：CyberDog 2（铁蛋 2）**

![Python](https://img.shields.io/badge/Python-3.8+-3776AB?style=for-the-badge&logo=python&logoColor=white)
![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white)
![LCM](https://img.shields.io/badge/LCM-1.5-4A90D9?style=for-the-badge)
![OpenCV](https://img.shields.io/badge/OpenCV-4.x-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white)

*基于 ROS2 与 LCM 通信架构的 CyberDog 2 仿生四足机器人控制与视觉导航系统*

</div>

---

## 📋 队伍信息

| 项目 | 内容 |
| :--- | :--- |
| **所属高校** | 国防科技大学 |
| **队伍名称** | doege |
| **队伍 ID** | T202690002999613 |
| **参赛赛道** | 智能系统创新设计赛（小米杯） |

---

## ⚙️ 环境依赖与配置

本项目支持在 **Ubuntu 22.04 (ROS2 Humble)** 下运行，或者使用官方提供的 Docker 镜像。

```bash
# 1. 安装 Python 依赖
pip install -r requirements.txt

# 2. 激活 ROS2 环境 (若使用官方镜像，则默认已配置)
source /opt/ros/humble/setup.bash
```



---

## 📁 核心代码结构

```text
.
├── doge_base.py              # 🐕 核心底层封装 (LCM+ROS2 通信/相机获取/基础运动)
├── motion_list.py            # 🏃 预设动作库 (步态 Mode / Gait ID 枚举与快捷调用)
├── motion_truth.py           # 🎯 闭环运动控制 (基于真值反馈实现精准导航)
├── eight_neighbor_tracker.py # 👁️ 视觉循迹算法 (无 ROS 依赖的纯 CV 八邻域追踪)
├── test/                     # 🧪 测试代码库 (包含步态、跳跃、视觉追踪等 20+ 单项测试)
├── wyx/                      # 📍 位置监控工具箱 (含真值追踪、里程计漂移监控)
├── lyy/                      # 🧑‍💻 集成工作区 (含全流程任务脚本 run_all.py 等)
├── syf/                      # 🧑‍💻 syf 同学工作目录
├── grq/                      # 🧑‍💻 grq 同学工作目录
└── docs/                     # 📖 参考配置文档目录 (步态参数 TOML 文件等)
```

---

## 🚀 快速上手

**运行全流程竞赛任务代码：**

```bash
python3 lyy/run_all.py
```

**单项功能测试与调试（示例）：**
```bash
# 1. 测试中速小跑等基础步态
python3 test/test_trot_fast.py

# 2. 实时监控仿真器机器狗位置与真值
python3 wyx/monitor_ground_truth.py
```

---

## 📚 参考文档与资料

| 资料类型 | 链接 |
| :--- | :--- |
| **CyberDog2 官方文档** | [🔗 铁蛋运动控制二次开发接口文档](https://miroboticslab.github.io/blogs/#/) |
| **CyberDog2 源码** | [🔗 MiRoboticsLab/cyberdog_ws](https://github.com/MiRoboticsLab/cyberdog_ws) |
| **环境配置教程** | [🔗 小米杯环境配置全流程 (CSDN)](https://blog.csdn.net/mimkjiom/article/details/146302038) |
| **开发视频教程** | [🔗 同济子豪兄 CyberDog2 教程 (B站/GitHub)](https://github.com/TommyZihao/CyberDog2_Tutorials) |

---

<div align="center">

## 🎬 参赛作品与设计报告

**本项目的完整设计思路、技术总结以及仿真视频均已整理为独立文档。**

[![获取参赛作品附件](https://img.shields.io/badge/获取参赛作品附件-百度网盘-06A5FF?style=for-the-badge&logo=baidu)](https://pan.baidu.com/s/1Cu_m40aYNcb6lKl1OxlJVA?pwd=2026)

**🔑 提取码**：`2026`

<br>
</div>