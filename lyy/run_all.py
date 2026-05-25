#!/usr/bin/env python3
"""
run_all.py - 全赛道总控程序

运行顺序:
  wyx/nav_path.py      → 阶段1: 导航到第三赛段起点
  lyy/doge_step3_fish.py → 阶段2: 鱼眼视觉S弯循迹
  wyx/nav_path4.py     → 阶段3: 障碍物匍匐+跳跃
  lyy/doge_step5_modify2.py → 阶段4: 独木桥身体平行中线
  wyx/nav_path6.py     → 阶段5: 最后冲刺+跳跃

用法:
  source /opt/ros/galactic/setup.bash
  source /home/cyberdog_sim/install/setup.bash
  python3 /home/doege/lyy/run_all.py
"""

import subprocess
import sys
import os
import time

LYY_DIR = os.path.dirname(os.path.abspath(__file__))
DOEGE_DIR = os.path.dirname(LYY_DIR)
WYX_DIR = os.path.join(DOEGE_DIR, 'wyx')

STAGES = [
    ("阶段1: 导航至S弯起点", os.path.join(WYX_DIR, 'nav_path.py')),
    ("阶段2: 鱼眼S弯循迹",   os.path.join(LYY_DIR, 'doge_step3_fish2.py')),
    ("阶段3: 障碍物匍匐",    os.path.join(WYX_DIR, 'nav_path4.py')),
    ("阶段4: 独木桥",        os.path.join(LYY_DIR, 'doge_step5_modify2.py')),
    ("阶段5: 最后冲刺",      os.path.join(WYX_DIR, 'nav_path6.py')),
]


def run_stage(name, script):
    print(f"\n{'#'*60}")
    print(f"# {name}")
    print(f"# 脚本: {script}")
    print(f"{'#'*60}\n")

    result = subprocess.run(
        [sys.executable, script],
        cwd=DOEGE_DIR,
    )

    if result.returncode != 0:
        print(f"\n!!! {name} 异常退出 (code={result.returncode}) !!!")
        return False

    print(f"\n>>> {name} 完成")
    time.sleep(1.0)
    return True


def main():
    print("=" * 60)
    print("  全赛道总控程序")
    print(f"  共 {len(STAGES)} 个阶段")
    print("=" * 60)

    for name, script in STAGES:
        if not os.path.exists(script):
            print(f"!!! 脚本不存在: {script}")
            continue

        ok = run_stage(name, script)
        if not ok:
            print(f"\n>>> 在 {name} 中止")
            break

    print("\n" + "=" * 60)
    print("  全部完成")
    print("=" * 60)


if __name__ == '__main__':
    main()
