#!/usr/bin/env python3
"""
example_go_to_goal.py - 运动到 (10, 10) 坐标点
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from wyx.go_to_goal import GoToGoal

nav = GoToGoal(max_speed=0.6, gait_id=10)

try:
    nav.start()
    nav.go_to(10.0, 10.0)
except KeyboardInterrupt:
    print("\n中断")

nav.stop()
