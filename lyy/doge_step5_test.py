#!/usr/bin/env python3
"""
doge_step5_test.py - posture test for stage 5 bridge

Goal: help align body with track by testing pose control (mode=21)
and locomotion (mode=11) rpy_des settings.
"""

import os
import sys
import time

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(CURRENT_DIR)
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from motion_list import MotionLib, GaitId

# =========================
# Tunable parameters
# =========================
# Body attitude (rad). Positive yaw turns left, negative yaw turns right.
TARGET_ROLL = 0.00
TARGET_PITCH = -0.08
TARGET_YAW = 0.00

# Locomotion parameters
GAIT_ID = GaitId.TROT_SLOW
VX = 0.12
VY = 0.035
WZ = 0.00
HEIGHT = 0.22
STEP_H = 0.05

# Timing
POSE_TIME_MS = 800
MOVE_DURATION_S = 8.0
HEARTBEAT_DT = 0.05

# =========================
# Test flow
# =========================

def main():
    motion = MotionLib()
    try:
        print("[1] stand up")
        motion.stand_up()
        time.sleep(1.0)

        print("[2] pose align (mode=21)")
        motion.set_pose(rpy=[TARGET_ROLL, TARGET_PITCH, TARGET_YAW], duration=POSE_TIME_MS)
        time.sleep(0.3)

        print("[3] locomotion with rpy hold (mode=11)")
        t0 = time.time()
        while time.time() - t0 < MOVE_DURATION_S:
            motion.move(
                GAIT_ID,
                vx=VX,
                vy=VY,
                wz=WZ,
                height=HEIGHT,
                step_h=STEP_H,
                rpy=[TARGET_ROLL, TARGET_PITCH, TARGET_YAW],
            )
            time.sleep(HEARTBEAT_DT)

        print("[4] stop and reset pose")
        motion.stop()
        motion.set_pose(rpy=[0.0, 0.0, 0.0], duration=500)
        time.sleep(0.3)

        print("[5] lie down")
        motion.lie_down()

    except KeyboardInterrupt:
        print("\nInterrupted, stopping safely...")
        motion.stop()
        motion.lie_down()
    finally:
        motion.quit()


if __name__ == "__main__":
    main()
