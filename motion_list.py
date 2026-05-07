#!/usr/bin/env python3
"""
motion_list.py - CyberDog 运动控制完整封装库
基于 LCM 通信，提供所有预设动作的统一 API
可被其他脚本 import 作为头文件使用

参考文档: https://miroboticslab.github.io/blogs/#/cn/cyberdog_loco_cn
源码定义: cyberdog_locomotion/common/include/control_flags_release.hpp

使用方式:
    from motion_list import MotionLib, MotionMode, GaitId, MotionId, JumpId

    motion = MotionLib()
    motion.stand_up()
    motion.trot_medium(vx=0.3, duration=3.0)
    motion.turn_left(90)
    motion.ballet()
    motion.lie_down()
    motion.quit()
"""
import lcm
import sys
import os
import time
import math
from threading import Thread, Lock

sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')
from robot_control_cmd_lcmt import robot_control_cmd_lcmt
from robot_control_response_lcmt import robot_control_response_lcmt
from file_send_lcmt import file_send_lcmt


# ============================================================
# 常量定义
# ============================================================

class MotionMode:
    """运控模式 (mode 字段)"""
    OFF = 0
    QP_STAND = 3
    PURE_DAMPER = 7
    LIFTED = 9
    LOCOMOTION = 11
    RECOVERY_STAND = 12
    MOTOR_CTRL = 15
    JUMP_3D = 16
    POSE_CTRL = 21
    FORCE_JUMP = 22
    MOTION = 62
    TWO_LEG_STAND = 64
    RL_RESET = 80
    RL_RAPID = 81


class GaitId:
    """行走步态 (mode=11 下的 gait_id 字段)"""
    STAND = 1
    PRONK = 2
    TROT_MEDIUM = 3
    PASSIVE_TROT = 4
    FLYING_TROT = 5
    WALK = 6
    BOUND = 7
    PACE = 8
    TROT_10V5 = 9
    TROT_FAST = 10
    TROT_8V3 = 11
    TROT_8V3_FOLLOW = 12
    TROT_10V4_FOLLOW = 13
    TROT_12V6_FOLLOW = 14
    TROT_14V8_FOLLOW = 15
    TROT_16V10_FOLLOW = 16
    TROT_18V11_FOLLOW = 17
    TROT_22V14_FOLLOW = 18
    TROT_24V16_FOLLOW = 19
    TROT_12V6 = 20
    TROT_14V8 = 21
    TROT_16V10 = 22
    TROT_18V11 = 23
    TROT_20V12 = 24
    TROT_22V14 = 25
    TROT_24V16 = 26
    TROT_SLOW = 27
    TROT_20V12_FOLLOW = 28
    TROT_AUTO = 29
    STAND_PASSIVE = 30
    STAND_NO_PR = 31
    NON_PERIODIC_00 = 40
    NON_PERIODIC_01 = 41
    NON_PERIODIC_02 = 42
    NON_PERIODIC_03 = 43
    NON_PERIODIC_04 = 44
    NON_PERIODIC_05 = 45
    NON_PERIODIC_06 = 46
    NON_PERIODIC_07 = 47
    NON_PERIODIC_08 = 48
    NON_PERIODIC_09 = 49
    SPECIAL_PRONK = 50
    SPECIAL_TROT = 51
    DIAGONAL_LEFT = 52
    DIAGONAL_RIGHT = 53
    TROT_SWING = 55
    TROT_IN_OUT = 56
    TROT_PITCH = 57
    MOONWALK_LEFT = 58
    MOONWALK_RIGHT = 59
    WALK_WAVE = 60
    FRONT_LIFT_IN = 61
    FRONT_LIFT_LEFT = 62
    FRONT_LIFT_SWITCH = 63
    REAR_LIFT_IN = 65
    REAR_LIFT_LEFT = 66
    REAR_LIFT_SWITCH = 67
    BALLET = 68
    BALLET_TRANS = 69
    PITCH_DOWN_LEFT = 70
    PITCH_DOWN_RIGHT = 71
    PACE_STRIDE_LEFT = 72
    PACE_STRIDE_RIGHT = 73
    MOON_SWITCH_LEFT = 74
    MOON_SWITCH_RIGHT = 75
    USER_GAIT_00 = 80
    USER_GAIT_01 = 81
    USER_GAIT_02 = 82
    USER_GAIT_03 = 83
    USER_GAIT_04 = 84
    USER_GAIT_05 = 85
    USER_GAIT_06 = 86
    USER_GAIT_07 = 87
    USER_GAIT_08 = 88
    USER_GAIT_09 = 89
    USER_GAIT_10 = 90
    USER_GAIT_11 = 91
    USER_GAIT_12 = 92
    USER_GAIT_13 = 93
    USER_GAIT_14 = 94
    USER_GAIT_15 = 95
    USER_GAIT_16 = 96
    USER_GAIT_17 = 97
    USER_GAIT_18 = 98
    USER_GAIT_19 = 99
    USER_GAIT_20 = 100
    USER_GAIT = 110
    LIB_GAIT_01 = 111
    LIB_GAIT_02 = 112


class MotionId:
    """预设动作 (mode=62 下的 gait_id 字段)"""
    ALL_IN_ONE = 0
    HI_FIVE_LEFT = 1
    HI_FIVE_RIGHT = 2
    SIT_DOWN = 3
    SWING_HIP = 4
    SWING_HEAD = 5
    STRETCH = 6
    SIT_DOWN_LEFT = 8
    SIT_DOWN_RIGHT = 9
    SIT_DOWN_SHAKE = 10
    BALLET = 11
    MOONWALK = 12
    FRONT_LIFT = 13
    REAR_LIFT = 14
    PITCH_LEFT = 15
    PITCH_RIGHT = 16
    DIAGONAL_RIGHT = 17
    DIAGONAL_LEFT = 18
    WALK_WAVE = 19
    TROT_IN_OUT = 20
    TROT_PITCH = 21
    FRONT_LIFT_FORWARD = 22
    REAR_LIFT_FORWARD = 23
    FRONT_SWITCH = 24
    REAR_SWITCH = 25
    JUMP_3D = 26
    TROT_SWING = 27
    SPECIAL_PRONK = 28
    SPECIAL_TROT = 29
    MOONWALK_LEFT = 30
    MOONWALK_RIGHT = 31
    MOONWALK_BACK = 32
    UP_DOWN = 33
    PUSH_UP = 34
    STRIDE_POS = 60
    STRIDE_NEG = 61
    PITCH_GAIN = 70
    DANCE_SET_1 = 111
    DANCE_SET_2 = 112


class JumpId:
    """跳跃动作 (mode=16 下的 gait_id 字段)"""
    YAW_POS_90 = 0
    X_POS_60 = 1
    Y_POS_20 = 2
    YAW_NEG_90 = 3
    X_POS_30 = 4
    Y_NEG_20 = 5
    Z_POS_30 = 6
    DOWN_STAIR = 9


# ============================================================
# LCM 通信层
# ============================================================

class Robot_Ctrl(object):
    """
    LCM 通信控制器
    - 接收: udpm://239.255.76.67:7670, channel: robot_control_response
    - 发送: udpm://239.255.76.67:7671, channel: robot_control_cmd
    """

    def __init__(self):
        self.rec_thread = Thread(target=self._rec_responce)
        self.send_thread = Thread(target=self._send_publish)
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
        self.lc_r.subscribe("robot_control_response", self._msg_handler)
        self.send_thread.start()
        self.rec_thread.start()

    def _msg_handler(self, channel, data):
        self.rec_msg = robot_control_response_lcmt().decode(data)
        if self.rec_msg.order_process_bar >= 95:
            self.mode_ok = self.rec_msg.mode
            self.gait_ok = self.rec_msg.gait_id
        else:
            self.mode_ok = 0

    def _rec_responce(self):
        while self.runing:
            self.lc_r.handle()
            time.sleep(0.002)

    def Wait_finish(self, mode, gait_id, timeout_s=10.0):
        """等待动作完成，带超时"""
        count = 0
        max_count = int(timeout_s / 0.005)
        while self.runing and count < max_count:
            if self.mode_ok == mode and self.gait_ok == gait_id:
                return True
            time.sleep(0.005)
            count += 1
        return False

    def Wait_finish_blocking(self, mode, gait_id):
        """等待动作完成，无超时（用于芭蕾舞等长时间动作）"""
        while self.runing:
            if self.mode_ok == mode and self.gait_ok == gait_id:
                return True
            time.sleep(0.005)
        return False

    def _send_publish(self):
        while self.runing:
            self.send_lock.acquire()
            if self.delay_cnt > 20:
                self.cmd_msg.life_count = (self.cmd_msg.life_count + 1) % 256
                if self.cmd_msg.life_count > 127:
                    self.cmd_msg.life_count -= 256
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
# 高层运动控制 API
# ============================================================

class MotionLib(object):
    """
    CyberDog 运动控制完整封装库

    使用方式:
        motion = MotionLib()
        motion.stand_up()
        motion.trot_medium(vx=0.3, duration=3.0)
        motion.ballet()
        motion.lie_down()
        motion.quit()
    """

    # 速度限制 (来自文档)
    VEL_MAX_XY = 1.6     # m/s
    VEL_MAX_YAW = 2.5    # rad/s
    STEP_HEIGHT_MAX = 0.06  # m (文档: 0~0.06m)
    POS_Z_MIN = 0.1      # m
    POS_Z_MAX = 0.32     # m
    RPY_MAX = 0.45       # rad

    def __init__(self):
        self.ctrl = Robot_Ctrl()
        self.ctrl.run()
        self.msg = robot_control_cmd_lcmt()

    # ----------------------------------------------------------
    # 生命周期
    # ----------------------------------------------------------

    def stand_up(self):
        """恢复站立 (mode=12)"""
        self.msg.mode = MotionMode.RECOVERY_STAND
        self.msg.gait_id = 0
        self.msg.life_count += 1
        self.ctrl.Send_cmd(self.msg)
        self.ctrl.Wait_finish(MotionMode.RECOVERY_STAND, 0)
        time.sleep(1.0)

    def lie_down(self):
        """趴下 (mode=7 PureDamper)"""
        self.msg.mode = MotionMode.PURE_DAMPER
        self.msg.gait_id = 0
        self.msg.life_count += 1
        self.ctrl.Send_cmd(self.msg)
        self.ctrl.Wait_finish(MotionMode.PURE_DAMPER, 0)

    def quit(self):
        """清理退出"""
        self.ctrl.quit()

    # ----------------------------------------------------------
    # 行走控制 (mode=11) — 不阻塞，调用后自行 sleep
    # ----------------------------------------------------------

    def move(self, gait_id, vx=0.0, vy=0.0, wz=0.0,
             height=0.25, step_h=0.06, rpy=None, duration=0):
        """
        通用行走接口 (mode=11)

        Args:
            gait_id: 步态 ID，如 GaitId.TROT_MEDIUM
            vx: 前进速度 m/s (正前负后，最大 1.6)
            vy: 侧移速度 m/s (正左负右，最大 1.6)
            wz: 转向速度 rad/s (正左负右，最大 2.5)
            height: 身体高度 m (0.1~0.32)
            step_h: 抬腿高度 m (0~0.06)
            rpy: [roll, pitch, yaw] 姿态角 rad，默认 [0,0,0]
            duration: 持续时间 ms，0=持续直到新指令
        """
        vx = max(-self.VEL_MAX_XY, min(self.VEL_MAX_XY, vx))
        vy = max(-self.VEL_MAX_XY, min(self.VEL_MAX_XY, vy))
        wz = max(-self.VEL_MAX_YAW, min(self.VEL_MAX_YAW, wz))
        step_h = max(0.0, min(self.STEP_HEIGHT_MAX, step_h))
        height = max(self.POS_Z_MIN, min(self.POS_Z_MAX, height))
        if rpy is None:
            rpy = [0.0, 0.0, 0.0]

        self.msg.mode = MotionMode.LOCOMOTION
        self.msg.gait_id = gait_id
        self.msg.vel_des = [vx, vy, wz]
        self.msg.pos_des = [0.0, 0.0, height]
        self.msg.step_height = [step_h, step_h]
        self.msg.rpy_des = rpy
        self.msg.duration = duration
        self.msg.life_count += 1
        self.ctrl.Send_cmd(self.msg)

    def stop(self):
        """停止行走（发送零速度）"""
        self.msg.mode = MotionMode.LOCOMOTION
        self.msg.vel_des = [0.0, 0.0, 0.0]
        self.msg.life_count += 1
        self.ctrl.Send_cmd(self.msg)
        time.sleep(0.5)

    # ----------------------------------------------------------
    # 常用步态快捷方法 (mode=11) — 不阻塞
    # ----------------------------------------------------------

    def trot_medium(self, vx=0.0, vy=0.0, wz=0.0, **kwargs):
        """中速踱步 (gait_id=3)"""
        self.move(GaitId.TROT_MEDIUM, vx, vy, wz, **kwargs)

    def trot_fast(self, vx=0.0, vy=0.0, wz=0.0, **kwargs):
        """快速小跑 (gait_id=10)"""
        self.move(GaitId.TROT_FAST, vx, vy, wz, **kwargs)

    def trot_slow(self, vx=0.0, vy=0.0, wz=0.0, **kwargs):
        """慢速踱步 (gait_id=27)"""
        self.move(GaitId.TROT_SLOW, vx, vy, wz, **kwargs)

    def trot_auto(self, vx=0.0, vy=0.0, wz=0.0, **kwargs):
        """自变频步态 (gait_id=26)"""
        self.move(GaitId.TROT_24V16, vx, vy, wz, **kwargs)

    def pronk(self, vx=0.0, vy=0.0, wz=0.0, **kwargs):
        """四腿蹦跳 (gait_id=2)"""
        self.move(GaitId.PRONK, vx, vy, wz, **kwargs)

    def bound(self, vx=0.0, vy=0.0, wz=0.0, **kwargs):
        """四足跳跑 (gait_id=7)"""
        self.move(GaitId.BOUND, vx, vy, wz, **kwargs)

    def walk(self, vx=0.0, vy=0.0, wz=0.0, **kwargs):
        """步行 (gait_id=6)"""
        self.move(GaitId.WALK, vx, vy, wz, **kwargs)

    def pace(self, vx=0.0, vy=0.0, wz=0.0, **kwargs):
        """侧步 (gait_id=8)"""
        self.move(GaitId.PACE, vx, vy, wz, **kwargs)

    # ----------------------------------------------------------
    # 弯曲腿前进 (趴着走) — 自定义步态
    # ----------------------------------------------------------

    def crawl_forward(self, vx=0.15, duration=0, **kwargs):
        """
        弯曲腿前进 (趴着走) - 使用低位踱步步态

        直接用 locomotion 模式，持续发送低高度 + 大前倾。
        身体高度 0.1m + 前倾 -0.35 rad ≈ 实际趴得很低。

        Args:
            vx: 前进速度 m/s，默认 0.15 (较慢)
            duration: 持续时间 ms，0=持续直到新指令
        """
        self.move(GaitId.TROT_MEDIUM, vx=vx, height=0.1, step_h=0.015,
                  rpy=[0.0, -0.35, 0.0], duration=duration, **kwargs)

    def crawl_forward_distance(self, distance_m, speed=0.15):
        """
        弯曲腿前进指定距离

        Args:
            distance_m: 前进距离 m
            speed: 前进速度 m/s，默认 0.15
        """
        speed = min(speed, self.VEL_MAX_XY)
        duration = abs(distance_m) / speed
        sign = 1 if distance_m >= 0 else -1
        t0 = time.time()
        while time.time() - t0 < duration:
            self.move(GaitId.TROT_MEDIUM, vx=sign * speed, height=0.1,
                      step_h=0.015, rpy=[0.0, -0.35, 0.0])
            time.sleep(0.05)
        self.stop()

    def crawl_walk(self, duration_s=10.0):
        """
        弯曲腿前进 (趴着走) - 使用自定义步态

        使用 mode=62, gait_id=110 自定义步态，保持低姿态前进。
        通过 TOML 文件定义步态，不需要在 POSE_CTRL 和 LOCOMOTION 之间切换。

        Args:
            duration_s: 执行时间 (秒)，默认 10 秒
        """
        import toml
        import copy
        import math

        # 步态文件路径
        gait_dir = '/home/doege/docs/loco_hl_example/customized_gait_bent_walk'
        params_file = os.path.join(gait_dir, 'Gait_Params_bent_walk.toml')
        def_file = os.path.join(gait_dir, 'Gait_Def_bent_walk.toml')
        list_file = os.path.join(gait_dir, 'Usergait_List_bent_walk.toml')

        # 创建 file_send_lcmt 消息
        usergait_msg = file_send_lcmt()

        # 读取并映射步态参数
        robot_cmd = {
            'mode': 0, 'gait_id': 0, 'contact': 0, 'life_count': 0,
            'vel_des': [0.0, 0.0, 0.0],
            'rpy_des': [0.0, 0.0, 0.0],
            'pos_des': [0.0, 0.0, 0.0],
            'acc_des': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            'ctrl_point': [0.0, 0.0, 0.0],
            'foot_pose': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            'step_height': [0.0, 0.0],
            'value': 0, 'duration': 0
        }

        steps = toml.load(params_file)
        full_steps = {'step': [robot_cmd]}
        k = 0
        for i in steps['step']:
            cmd = copy.deepcopy(robot_cmd)
            cmd['duration'] = i['duration']
            if i['type'] == 'usergait':
                cmd['mode'] = 11
                cmd['gait_id'] = 110
                cmd['vel_des'] = i['body_vel_des']
                cmd['rpy_des'] = i['body_pos_des'][0:3]
                cmd['pos_des'] = i['body_pos_des'][3:6]
                cmd['foot_pose'][0:2] = i['landing_pos_des'][0:2]
                cmd['foot_pose'][2:4] = i['landing_pos_des'][3:5]
                cmd['foot_pose'][4:6] = i['landing_pos_des'][6:8]
                cmd['ctrl_point'][0:2] = i['landing_pos_des'][9:11]
                cmd['step_height'][0] = math.ceil(i['step_height'][0] * 1e3) + math.ceil(i['step_height'][1] * 1e3) * 1e3
                cmd['step_height'][1] = math.ceil(i['step_height'][2] * 1e3) + math.ceil(i['step_height'][3] * 1e3) * 1e3
                cmd['acc_des'] = i['weight']
                cmd['value'] = i['use_mpc_traj']
                cmd['contact'] = math.floor(i['landing_gain'] * 1e1)
                cmd['ctrl_point'][2] = i['mu']
            if k == 0:
                full_steps['step'] = [cmd]
            else:
                full_steps['step'].append(cmd)
            k += 1

        # 写入映射后的完整参数文件
        full_params_file = os.path.join(gait_dir, 'Gait_Params_bent_walk_full.toml')
        with open(full_params_file, 'w') as f:
            f.write("# Gait Params\n")
            f.writelines(toml.dumps(full_steps))

        # 发送步态定义文件
        with open(def_file, 'r') as f:
            usergait_msg.data = f.read()
            self.ctrl.lc_s.publish("user_gait_file", usergait_msg.encode())
        time.sleep(0.5)

        # 发送步态参数文件
        with open(full_params_file, 'r') as f:
            usergait_msg.data = f.read()
            self.ctrl.lc_s.publish("user_gait_file", usergait_msg.encode())
        time.sleep(0.1)

        # 按 Usergait_List 发送执行序列
        list_steps = toml.load(list_file)
        for step in list_steps['step']:
            self.msg.mode = step['mode']
            self.msg.value = step['value']
            self.msg.contact = step['contact']
            self.msg.gait_id = step['gait_id']
            self.msg.duration = step['duration']
            self.msg.life_count += 1
            for i in range(3):
                self.msg.vel_des[i] = step['vel_des'][i]
                self.msg.rpy_des[i] = step['rpy_des'][i]
                self.msg.pos_des[i] = step['pos_des'][i]
                self.msg.acc_des[i] = step['acc_des'][i]
                self.msg.acc_des[i + 3] = step['acc_des'][i + 3]
                self.msg.foot_pose[i] = step['foot_pose'][i]
                self.msg.ctrl_point[i] = step['ctrl_point'][i]
            for i in range(2):
                self.msg.step_height[i] = step['step_height'][i]
            self.ctrl.Send_cmd(self.msg)
            time.sleep(0.1)

        # 心跳维持指定时长
        heartbeat_count = int(duration_s / 0.2)
        for _ in range(heartbeat_count):
            self.ctrl.Send_cmd(self.msg)
            time.sleep(0.2)

        # 清理临时文件
        if os.path.exists(full_params_file):
            os.remove(full_params_file)

    # ----------------------------------------------------------
    # 距离/角度行走 — 阻塞
    # ----------------------------------------------------------

    def walk_forward(self, distance_m, speed=0.3, gait_id=GaitId.TROT_MEDIUM):
        """前进指定距离"""
        speed = min(speed, self.VEL_MAX_XY)
        duration = abs(distance_m) / speed
        sign = 1 if distance_m >= 0 else -1
        t0 = time.time()
        while time.time() - t0 < duration:
            self.move(gait_id, vx=sign * speed)
            time.sleep(0.05)
        self.stop()

    def walk_backward(self, distance_m, speed=0.2, gait_id=GaitId.TROT_MEDIUM):
        """后退指定距离"""
        self.walk_forward(-distance_m, speed, gait_id)

    def strafe_left(self, distance_m, speed=0.15, gait_id=GaitId.TROT_MEDIUM):
        """左横移指定距离"""
        speed = min(speed, self.VEL_MAX_XY)
        duration = abs(distance_m) / speed
        t0 = time.time()
        while time.time() - t0 < duration:
            self.move(gait_id, vy=speed)
            time.sleep(0.05)
        self.stop()

    def strafe_right(self, distance_m, speed=0.15, gait_id=GaitId.TROT_MEDIUM):
        """右横移指定距离"""
        speed = min(speed, self.VEL_MAX_XY)
        duration = abs(distance_m) / speed
        t0 = time.time()
        while time.time() - t0 < duration:
            self.move(gait_id, vy=-speed)
            time.sleep(0.05)
        self.stop()

    def turn_left(self, angle_deg, yaw_rate=0.5, gait_id=GaitId.TROT_MEDIUM):
        """左转指定角度"""
        angle_rad = math.radians(abs(angle_deg))
        duration = angle_rad / yaw_rate * 1.1
        sign = 1 if angle_deg >= 0 else -1
        steps = int(duration / 0.05)
        for _ in range(steps):
            self.move(gait_id, wz=sign * yaw_rate)
            time.sleep(0.05)
        self.stop()

    def turn_right(self, angle_deg, yaw_rate=0.5, gait_id=GaitId.TROT_MEDIUM):
        """右转指定角度"""
        self.turn_left(-angle_deg, yaw_rate, gait_id)

    # ----------------------------------------------------------
    # 姿态控制 (mode=21)
    # ----------------------------------------------------------

    def set_pose(self, rpy=None, pos=None, duration=500):
        """
        设置姿态 (mode=21)

        Args:
            rpy: [roll, pitch, yaw] rad
            pos: [x, y, z] m，质心位置偏移量（默认 [0,0,0]）
            duration: 执行时间 ms
        """
        if rpy is None:
            rpy = [0.0, 0.0, 0.0]
        self.msg.mode = MotionMode.POSE_CTRL
        self.msg.gait_id = 0
        self.msg.rpy_des = rpy
        self.msg.duration = duration
        if pos is not None:
            self.msg.pos_des = pos
        if duration > 0:
            self.msg.contact = 0x0F
        self.msg.life_count += 1
        self.ctrl.Send_cmd(self.msg)
        if duration > 0:
            time.sleep(duration / 1000.0 + 0.1)

    def set_height(self, z):
        """设置身体高度 m (0.1~0.32)，使用 gait_id=5 (AMBLE)"""
        z = max(self.POS_Z_MIN, min(self.POS_Z_MAX, z))
        self.msg.mode = MotionMode.POSE_CTRL
        self.msg.gait_id = 5
        self.msg.rpy_des = [0.0, 0.0, 0.0]
        self.msg.pos_des = [0.0, 0.0, z]
        self.msg.duration = 400
        self.msg.contact = 0x0F
        self.msg.life_count += 1
        self.ctrl.Send_cmd(self.msg)
        time.sleep(1.0)

    def head_up(self, pitch=0.3):
        """抬头 (pitch 正值 = 头部抬起)"""
        pitch = min(pitch, self.RPY_MAX)
        self.msg.mode = MotionMode.POSE_CTRL
        self.msg.gait_id = 0
        self.msg.rpy_des = [0.0, pitch, 0.0]
        self.msg.duration = 500
        self.msg.life_count += 1
        self.ctrl.Send_cmd(self.msg)
        time.sleep(0.5)

    def head_down(self, pitch=0.3):
        """低头 (pitch 负值 = 头部低下)"""
        pitch = min(pitch, self.RPY_MAX)
        self.msg.mode = MotionMode.POSE_CTRL
        self.msg.gait_id = 0
        self.msg.rpy_des = [0.0, -pitch, 0.0]
        self.msg.duration = 300
        self.msg.life_count += 1
        self.ctrl.Send_cmd(self.msg)
        time.sleep(0.3)

    # ----------------------------------------------------------
    # 预设动作 (mode=62) — 阻塞等待完成
    # ----------------------------------------------------------

    def _do_motion(self, motion_id, blocking=True):
        """执行预设动作"""
        self.msg.mode = MotionMode.MOTION
        self.msg.gait_id = motion_id
        self.msg.life_count += 1
        self.ctrl.Send_cmd(self.msg)
        if blocking:
            self.ctrl.Wait_finish_blocking(MotionMode.MOTION, motion_id)

    def motion(self, motion_id):
        """执行指定预设动作 (mode=62)，阻塞等待完成"""
        self._do_motion(motion_id, blocking=True)

    def shake_hand(self):
        """握手 (gait_id=2)"""
        self._do_motion(MotionId.HI_FIVE_RIGHT)

    def shake_hand_left(self):
        """左手击掌 (gait_id=1)"""
        self._do_motion(MotionId.HI_FIVE_LEFT)

    def sit_down(self):
        """坐下 (gait_id=3)"""
        self._do_motion(MotionId.SIT_DOWN)

    def swing_hip(self):
        """扭臀 (gait_id=4)"""
        self._do_motion(MotionId.SWING_HIP)

    def swing_head(self):
        """摇头 (gait_id=5)"""
        self._do_motion(MotionId.SWING_HEAD)

    def stretch(self):
        """伸懒腰 (gait_id=6)"""
        self._do_motion(MotionId.STRETCH)

    def sit_down_left(self):
        """左坐下 (gait_id=8)"""
        self._do_motion(MotionId.SIT_DOWN_LEFT)

    def sit_down_right(self):
        """右坐下 (gait_id=9)"""
        self._do_motion(MotionId.SIT_DOWN_RIGHT)

    def sit_down_shake(self):
        """坐下摇摆 (gait_id=10)"""
        self._do_motion(MotionId.SIT_DOWN_SHAKE)

    def ballet(self):
        """芭蕾舞 (gait_id=11)"""
        self._do_motion(MotionId.BALLET)

    def moonwalk(self):
        """太空步 (gait_id=12)"""
        self._do_motion(MotionId.MOONWALK)

    def front_lift(self):
        """前腿抬起 (gait_id=13)"""
        self._do_motion(MotionId.FRONT_LIFT)

    def rear_lift(self):
        """后腿抬起 (gait_id=14)"""
        self._do_motion(MotionId.REAR_LIFT)

    def pitch_left(self):
        """左侧倾斜 (gait_id=15)"""
        self._do_motion(MotionId.PITCH_LEFT)

    def pitch_right(self):
        """右侧倾斜 (gait_id=16)"""
        self._do_motion(MotionId.PITCH_RIGHT)

    def diagonal_right(self):
        """右对角 (gait_id=17)"""
        self._do_motion(MotionId.DIAGONAL_RIGHT)

    def diagonal_left(self):
        """左对角 (gait_id=18)"""
        self._do_motion(MotionId.DIAGONAL_LEFT)

    def walk_wave(self):
        """行走波浪 (gait_id=19)"""
        self._do_motion(MotionId.WALK_WAVE)

    def trot_in_out(self):
        """内外八小跑 (gait_id=20)"""
        self._do_motion(MotionId.TROT_IN_OUT)

    def trot_pitch(self):
        """俯仰小跑 (gait_id=21)"""
        self._do_motion(MotionId.TROT_PITCH)

    def front_switch(self):
        """前腿切换 (gait_id=24)"""
        self._do_motion(MotionId.FRONT_SWITCH)

    def rear_switch(self):
        """后腿切换 (gait_id=25)"""
        self._do_motion(MotionId.REAR_SWITCH)

    def motion_jump_3d(self):
        """3D跳跃 (gait_id=26)"""
        self._do_motion(MotionId.JUMP_3D)

    def trot_swing(self):
        """摇摆小跑 (gait_id=27)"""
        self._do_motion(MotionId.TROT_SWING)

    def special_pronk(self):
        """特殊蹦跳 (gait_id=28)"""
        self._do_motion(MotionId.SPECIAL_PRONK)

    def special_trot(self):
        """特殊小跑 (gait_id=29)"""
        self._do_motion(MotionId.SPECIAL_TROT)

    def moonwalk_left(self):
        """左太空步 (gait_id=30)"""
        self._do_motion(MotionId.MOONWALK_LEFT)

    def moonwalk_right(self):
        """右太空步 (gait_id=31)"""
        self._do_motion(MotionId.MOONWALK_RIGHT)

    def moonwalk_back(self):
        """后退太空步 (gait_id=32)"""
        self._do_motion(MotionId.MOONWALK_BACK)

    def up_down(self):
        """上下起伏 (gait_id=33)"""
        self._do_motion(MotionId.UP_DOWN)

    def push_up(self):
        """俯卧撑 (gait_id=34)"""
        self._do_motion(MotionId.PUSH_UP)

    def dance_set_1(self):
        """舞蹈组合1 (gait_id=111)"""
        self._do_motion(MotionId.DANCE_SET_1)

    def dance_set_2(self):
        """舞蹈组合2 (gait_id=112)"""
        self._do_motion(MotionId.DANCE_SET_2)

    # ----------------------------------------------------------
    # 跳跃动作 (mode=16) — 阻塞等待完成
    # ----------------------------------------------------------

    def jump(self, jump_id, wait_s=3.0):
        """执行指定跳跃 (mode=16)，等待固定时间后恢复站立

        Args:
            jump_id: 跳跃动作 ID，如 JumpId.X_POS_60
            wait_s: 跳跃等待时间秒，默认 3.0
        """
        self.msg.mode = MotionMode.JUMP_3D
        self.msg.gait_id = jump_id
        self.msg.life_count += 1
        self.ctrl.Send_cmd(self.msg)
        time.sleep(wait_s)
        self.stand_up()

    def jump_forward(self):
        """前跳 (gait_id=1, x+60)"""
        self.jump(JumpId.X_POS_60)

    def jump_forward_small(self):
        """小前跳 (gait_id=4, x+30)"""
        self.jump(JumpId.X_POS_30)

    def jump_left(self):
        """左跳 (gait_id=2, y+20)"""
        self.jump(JumpId.Y_POS_20)

    def jump_right(self):
        """右跳 (gait_id=5, y-20)"""
        self.jump(JumpId.Y_NEG_20)

    def jump_yaw_left(self):
        """左旋跳 (gait_id=0, yaw+90)"""
        self.jump(JumpId.YAW_POS_90)

    def jump_yaw_right(self):
        """右旋跳 (gait_id=3, yaw-90)"""
        self.jump(JumpId.YAW_NEG_90)

    def jump_up(self):
        """原地跳高 (gait_id=6, z+30)"""
        self.jump(JumpId.Z_POS_30)

    def jump_down_stair(self):
        """跳下台阶 (gait_id=9)"""
        self.jump(JumpId.DOWN_STAIR)

    # ----------------------------------------------------------
    # 力控跳跃 (mode=22)
    # ----------------------------------------------------------

    def force_jump(self, acc=None):
        """
        力控跳跃 (mode=22)

        Args:
            acc: [6个加速度参数]，默认全零
        """
        if acc is None:
            acc = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.msg.mode = MotionMode.FORCE_JUMP
        self.msg.gait_id = 0
        self.msg.acc_des = acc
        self.msg.life_count += 1
        self.ctrl.Send_cmd(self.msg)

    # ----------------------------------------------------------
    # 双腿站立 (mode=64)
    # ----------------------------------------------------------

    def two_leg_stand(self):
        """双腿站立 (mode=64)"""
        self.msg.mode = MotionMode.TWO_LEG_STAND
        self.msg.gait_id = 0
        self.msg.life_count += 1
        self.ctrl.Send_cmd(self.msg)
        self.ctrl.Wait_finish(MotionMode.TWO_LEG_STAND, 0)


# ============================================================
# 模块级便捷函数
# ============================================================

_motion_instance = None


def _get_motion():
    global _motion_instance
    if _motion_instance is None:
        _motion_instance = MotionLib()
    return _motion_instance


def stand_up():
    """恢复站立"""
    _get_motion().stand_up()


def lie_down():
    """趴下"""
    _get_motion().lie_down()


def crawl_forward(vx=0.15, duration=0):
    """弯曲腿前进 (趴着走)"""
    _get_motion().crawl_forward(vx, duration)


def crawl_walk(duration_s=10.0):
    """弯曲腿前进 (趴着走) - 使用自定义步态"""
    _get_motion().crawl_walk(duration_s)


def stop():
    """停止行走"""
    _get_motion().stop()


# ============================================================
# 主入口 — 演示所有动作类别
# ============================================================

if __name__ == '__main__':
    motion = MotionLib()

    try:
        # 1. 站立
        print(">>> [1/8] 站立")
        motion.stand_up()

        # 2. 中速踱步前进 3 秒
        print(">>> [2/8] 中速踱步前进 3秒")
        motion.trot_medium(vx=0.3)
        time.sleep(3.0)
        motion.stop()

        # 3. 弯曲腿前进 (趴着走) 3 秒
        print(">>> [3/8] 弯曲腿前进 3秒")
        motion.crawl_forward(vx=0.15)
        time.sleep(3.0)
        motion.stop()

        # 4. 抬头低头
        print(">>> [4/8] 抬头/低头")
        motion.head_up(0.3)
        motion.head_down(0.3)

        # 5. 伸懒腰
        print(">>> [5/8] 伸懒腰")
        motion.stretch()

        # 6. 芭蕾舞
        print(">>> [6/8] 芭蕾舞")
        motion.ballet()

        # 7. 快速小跑 2 秒
        print(">>> [7/8] 快速小跑 2秒")
        motion.trot_fast(vx=1.0)
        time.sleep(2.0)
        motion.stop()

        # 8. 趴下
        print(">>> [8/8] 趴下")
        motion.lie_down()

        print(">>> 演示完成")

    except KeyboardInterrupt:
        print("\n中断，安全趴下")
        motion.lie_down()

    motion.quit()
