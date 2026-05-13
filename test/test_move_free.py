#!/usr/bin/env python3
"""
test_move_free.py — 自由速度控制测试 (mode=11, gait_id 可切换)
通过 move_free() 函数直接传入 vx/vy/wz 控制前后/左右/旋转速度

使用方式:
    from test_move_free import Robot_Ctrl, move_free, change_gait

    ctrl = Robot_Ctrl(); ctrl.run()
    msg = robot_control_cmd_lcmt()
    # ... 站立 ...
    move_free(ctrl, msg, vx=0.3)              # 前进 0.3m/s
    time.sleep(3.0)
    move_free(ctrl, msg, vy=0.2, wz=0.5)      # 左移+左转
    time.sleep(2.0)
    move_free(ctrl, msg, vx=0.0, vy=0.0)      # 停止

依赖: lcm, robot_control_cmd_lcmt, robot_control_response_lcmt
"""
import lcm
import sys
import time
from threading import Thread, Lock

sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')
from robot_control_cmd_lcmt import robot_control_cmd_lcmt
from robot_control_response_lcmt import robot_control_response_lcmt


# ============================================================
# 步态 ID 常量
# ============================================================
GAIT = {
    'TROT_MEDIUM': 3,
    'TROT_FAST': 10,
    'TROT_SLOW': 27,
    'PASSIVE_TROT': 4,
    'FLYING_TROT': 5,
    'BOUND': 7,
    'PRONK': 2,
    'WALK': 6,
    'PACE': 8,
}

GAIT_NAMES = {v: k for k, v in GAIT.items()}

# ============================================================
# 速度限幅
# ============================================================
_VEL_MAX_XY = 1.6
_VEL_MAX_YAW = 2.5
_POS_Z_MIN = 0.1
_POS_Z_MAX = 0.32
_STEP_H_MAX = 0.06


# ============================================================
# Robot_Ctrl — LCM 通信控制器 (与 test_trot_fast.py 一致)
# ============================================================
class Robot_Ctrl(object):
    def __init__(self):
        self.rec_thread = Thread(target=self.rec_responce)
        self.send_thread = Thread(target=self.send_publish)
        self.lc_r = lcm.LCM("udpm://239.255.76.67:7670?ttl=255")
        self.lc_s = lcm.LCM("udpm://239.255.76.67:7671?ttl=255")
        self.cmd_msg = robot_control_cmd_lcmt()
        self.rec_msg = robot_control_response_lcmt()
        self.send_lock = Lock()
        self.delay_cnt = 0
        self.mode_ok = 0
        self.gait_ok = 0
        self.runing = 1

    def run(self):
        self.lc_r.subscribe("robot_control_response", self.msg_handler)
        self.send_thread.start()
        self.rec_thread.start()

    def msg_handler(self, channel, data):
        self.rec_msg = robot_control_response_lcmt().decode(data)
        if self.rec_msg.order_process_bar >= 95:
            self.mode_ok = self.rec_msg.mode
            self.gait_ok = self.rec_msg.gait_id
        else:
            self.mode_ok = 0

    def rec_responce(self):
        while self.runing:
            self.lc_r.handle()
            time.sleep(0.002)

    def Wait_finish(self, mode, gait_id):
        count = 0
        while self.runing and count < 2000:
            if self.mode_ok == mode and self.gait_ok == gait_id:
                return True
            time.sleep(0.005)
            count += 1
        return False

    def send_publish(self):
        while self.runing:
            self.send_lock.acquire()
            if self.delay_cnt > 20:
                self.lc_s.publish("robot_control_cmd", self.cmd_msg.encode())
                self.delay_cnt = 0
            self.delay_cnt += 1
            self.send_lock.release()
            time.sleep(0.005)

    def Send_cmd(self, msg):
        self.send_lock.acquire()
        self.delay_cnt = 50
        self.cmd_msg = msg
        self.send_lock.release()

    def quit(self):
        self.runing = 0
        self.rec_thread.join()
        self.send_thread.join()


# ============================================================
# 高层控制函数
# ============================================================

def stand_up(ctrl, msg):
    """站立 (mode=12, RECOVERY_STAND)"""
    msg.mode = 12
    msg.gait_id = 0
    msg.life_count += 1
    ctrl.Send_cmd(msg)
    ctrl.Wait_finish(12, 0)
    time.sleep(1.0)


def lie_down(ctrl, msg):
    """趴下 (mode=7, PURE_DAMPER)"""
    msg.mode = 7
    msg.gait_id = 0
    msg.life_count += 1
    ctrl.Send_cmd(msg)
    ctrl.Wait_finish(7, 0)


def move_free(ctrl, msg, vx=0.0, vy=0.0, wz=0.0,
              gait_id=3, height=0.25, step_h=0.06):
    """
    自由速度控制 (mode=11, LOCOMOTION)
    非阻塞调用，发送后立即返回，用户自行 time.sleep() 控制时长

    Args:
        ctrl:      Robot_Ctrl 实例
        msg:       robot_control_cmd_lcmt 消息对象
        vx:        前进速度 m/s (正前负后, 最大 1.6)
        vy:        侧移速度 m/s (正左负右, 最大 1.6)
        wz:        旋转速度 rad/s (正左负右, 最大 2.5)
        gait_id:   步态 ID, 默认 3 (TROT_MEDIUM)
                   可用: 2=PRONK, 3=TROT_MEDIUM, 4=PASSIVE_TROT,
                         5=FLYING_TROT, 6=WALK, 7=BOUND, 8=PACE,
                         10=TROT_FAST, 27=TROT_SLOW
        height:    身体高度 m (0.1~0.32)
        step_h:    抬腿高度 m (0~0.06)

    Example:
        move_free(ctrl, msg, vx=0.3)                # 中速前进
        move_free(ctrl, msg, vy=0.2)                 # 左移
        move_free(ctrl, msg, vx=0.5, wz=0.3)        # 前进+左转
        move_free(ctrl, msg, vx=0.8, gait_id=10)    # 快速步态前进
        move_free(ctrl, msg, vx=0.0, vy=0.0, wz=0.0)  # 停止
    """
    vx = max(-_VEL_MAX_XY, min(_VEL_MAX_XY, vx))
    vy = max(-_VEL_MAX_XY, min(_VEL_MAX_XY, vy))
    wz = max(-_VEL_MAX_YAW, min(_VEL_MAX_YAW, wz))
    step_h = max(0.0, min(_STEP_H_MAX, step_h))
    height = max(_POS_Z_MIN, min(_POS_Z_MAX, height))

    msg.mode = 11
    msg.gait_id = gait_id
    msg.vel_des = [vx, vy, wz]
    msg.pos_des = [0.0, 0.0, height]
    msg.step_height = [step_h, step_h]
    msg.rpy_des = [0.0, 0.0, 0.0]
    msg.duration = 0
    msg.life_count += 1
    ctrl.Send_cmd(msg)


def change_gait(ctrl, msg, gait_id):
    """
    切换步态 (保持当前速度不变, 仅更换 gait_id)

    Example:
        change_gait(ctrl, msg, GAIT['TROT_FAST'])   # 切到快速小跑
        change_gait(ctrl, msg, GAIT['BOUND'])        # 切到跳跑
    """
    msg.gait_id = gait_id
    msg.life_count += 1
    ctrl.Send_cmd(msg)


def stop(ctrl, msg):
    """停止运动 (发送零速度, 保持站立)"""
    move_free(ctrl, msg, vx=0.0, vy=0.0, wz=0.0)


# ============================================================
# 测试入口
# ============================================================
def main():
    ctrl = Robot_Ctrl()
    ctrl.run()
    msg = robot_control_cmd_lcmt()

    try:
        # 1. 站立
        print(">>> 正在站立 (mode=12)...")
        stand_up(ctrl, msg)

        # 2. 演示: 前进 0.3m/s, 3秒
        print(">>> 中速前进 (vx=0.3, gait=3 TROT_MEDIUM) 3秒...")
        move_free(ctrl, msg, vx=0.3)
        time.sleep(3.0)

        # 3. 演示: 斜行 (前进+左移)
        print(">>> 右前方斜行 (vx=0.2, vy=-0.2) 2秒...")
        move_free(ctrl, msg, vx=0.2, vy=-0.2)
        time.sleep(2.0)

        # 4. 演示: 切换步态为快速小跑
        print(">>> 切换步态到 TROT_FAST (10), 前进 0.8m/s 3秒...")
        move_free(ctrl, msg, vx=0.8, gait_id=GAIT['TROT_FAST'])
        time.sleep(3.0)

        # 5. 演示: 原地左转
        print(">>> 原地左转 (wz=0.5) 2秒...")
        move_free(ctrl, msg, vx=0.0, wz=0.5)
        time.sleep(2.0)

        # 6. 演示: 切换步态回 TROT_MEDIUM + 后退
        print(">>> 切回 TROT_MEDIUM, 后退 (vx=-0.2) 2秒...")
        move_free(ctrl, msg, vx=-0.2, gait_id=GAIT['TROT_MEDIUM'])
        time.sleep(2.0)

        # 7. 停止
        print(">>> 停止...")
        stop(ctrl, msg)
        time.sleep(1.0)

        # 8. 趴下
        print(">>> 趴下 (mode=7)...")
        lie_down(ctrl, msg)

        print(">>> 测试完成")

    except KeyboardInterrupt:
        print("\n中断测试")
        stop(ctrl, msg)
        time.sleep(0.5)
        lie_down(ctrl, msg)

    ctrl.quit()
    sys.exit()


if __name__ == '__main__':
    main()
