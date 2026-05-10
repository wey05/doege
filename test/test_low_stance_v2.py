#!/usr/bin/env python3
"""
test_low_stance_v2.py — 低姿步态持续运行测试（三种方案）

问题: test_low_stance.py 用 mode=62 + Usergait_List(duration=7200)，
      低姿效果是对的但最多只能跑 ~7.2 秒，到期自动退出。

方案:
  C) 改 Usergait_List duration=7200→0，修复心跳 bug
  A) 跳过 Usergait_List，直接 mode=62 + gait_id=110 + duration=0
  B) 跳过 Usergait_List，用 mode=11 + gait_id=110 + duration=0 (周期步态)

用法:
  python3 test_low_stance_v2.py    # 默认方案 C
  python3 test_low_stance_v2.py A  # 方案 A
  python3 test_low_stance_v2.py B  # 方案 B
"""
import lcm
import sys
import os
import time
import toml
import copy
import math
from threading import Thread, Lock

sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')
from robot_control_cmd_lcmt import robot_control_cmd_lcmt
from robot_control_response_lcmt import robot_control_response_lcmt
from file_send_lcmt import file_send_lcmt

GAIT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                        'docs', 'loco_hl_example', 'customized_gait_low_stance')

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
        else:
            self.mode_ok = 0

    def rec_responce(self):
        while self.runing:
            self.lc_r.handle()
            time.sleep(0.002)

    def Wait_finish(self, mode, gait_id):
        while self.runing:
            if self.mode_ok == mode and self.gait_ok == gait_id:
                return True
            time.sleep(0.005)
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


def map_params_to_cmd(toml_params):
    full_steps = {'step': [robot_cmd]}
    k = 0
    for i in toml_params['step']:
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
    return full_steps


def send_gait_files():
    """发送步态定义和参数文件（所有方案共用）"""
    lcm_usergait = lcm.LCM("udpm://239.255.76.67:7671?ttl=255")
    usergait_msg = file_send_lcmt()

    params_file = os.path.join(GAIT_DIR, 'Gait_Params_low_stance.toml')
    steps = toml.load(params_file)
    full_steps = map_params_to_cmd(steps)

    full_params_file = os.path.join(GAIT_DIR, 'Gait_Params_low_stance_full.toml')
    with open(full_params_file, 'w') as f:
        f.write("# Gait Params\n")
        f.writelines(toml.dumps(full_steps))

    def_file = os.path.join(GAIT_DIR, 'Gait_Def_low_stance.toml')
    with open(def_file, 'r') as f:
        usergait_msg.data = f.read()
    lcm_usergait.publish("user_gait_file", usergait_msg.encode())
    time.sleep(0.5)

    with open(full_params_file, 'r') as f:
        usergait_msg.data = f.read()
    lcm_usergait.publish("user_gait_file", usergait_msg.encode())
    time.sleep(0.1)

    return full_params_file


# ================================================================
# 方案 C: Usergait_List + duration=0 + 修复心跳
# ================================================================

def test_plan_c(Ctrl, duration_s=15.0):
    """
    方案 C: 修改 Usergait_List 中 mode=62 的 duration 从 7200 → 0
    并修复心跳 bug（不再发送 mode=7 覆盖），使步态可无限持续
    """
    print(">>> [方案 C] Usergait_List duration=0 + 修复心跳")

    full_params_file = send_gait_files()

    list_file = os.path.join(GAIT_DIR, 'Usergait_List_low_stance.toml')
    list_steps = toml.load(list_file)

    msg = robot_control_cmd_lcmt()

    # 1) 只发送前两步: stand up (mode=12) → low stance (mode=62, duration=0)
    #    不发送 step 3 (mode=12) 和 step 4 (mode=7)，让 mode=62 持续运行
    steps_to_send = list_steps['step'][:2]
    for step in steps_to_send:
        msg.mode = step['mode']
        msg.value = step['value']
        msg.contact = step['contact']
        msg.gait_id = step['gait_id']
        msg.duration = step['duration']
        msg.life_count += 1
        for i in range(3):
            msg.vel_des[i] = step['vel_des'][i]
            msg.rpy_des[i] = step['rpy_des'][i]
            msg.pos_des[i] = step['pos_des'][i]
            msg.acc_des[i] = step['acc_des'][i]
            msg.acc_des[i + 3] = step['acc_des'][i + 3]
            msg.foot_pose[i] = step['foot_pose'][i]
            msg.ctrl_point[i] = step['ctrl_point'][i]
        for i in range(2):
            msg.step_height[i] = step['step_height'][i]
        Ctrl.Send_cmd(msg)
        time.sleep(0.1)

    # 2) 心跳：保持 mode=62 + gait_id=110，不发送 mode=7
    print(f">>> [C] 低姿步态执行中，持续 {duration_s} 秒...")
    msg.mode = 62          # 确保心跳维持正确的 mode
    msg.gait_id = 110
    msg.duration = 0       # 0 = 持续
    heartbeat_count = int(duration_s / 0.2)
    for _ in range(heartbeat_count):
        Ctrl.Send_cmd(msg)
        time.sleep(0.2)

    if os.path.exists(full_params_file):
        os.remove(full_params_file)


# ================================================================
# 方案 A: mode=62 + duration=0，跳过 Usergait_List
# ================================================================

def test_plan_a(Ctrl, duration_s=15.0):
    """
    方案 A: 发完步态文件后，不发 Usergait_List，
    直接构造 mode=62 + gait_id=110 + duration=0 命令，
    用心跳维持，主动停止。
    """
    print(">>> [方案 A] mode=62 + gait_id=110 + duration=0, 跳过 Usergait_List")

    full_params_file = send_gait_files()

    msg = robot_control_cmd_lcmt()

    # 1) 站立
    print(">>> [A] 站立...")
    msg.mode = 12
    msg.gait_id = 0
    msg.life_count += 1
    Ctrl.Send_cmd(msg)
    Ctrl.Wait_finish(12, 0)
    time.sleep(1.0)

    # 2) 直接发 mode=62 + gait_id=110 + duration=0
    print(f">>> [A] 低姿步态执行中，持续 {duration_s} 秒...")
    msg.mode = 62
    msg.gait_id = 110
    msg.duration = 0        # 持续运行
    msg.life_count += 1
    for i in range(3):
        msg.vel_des[i] = 0.0
        msg.rpy_des[i] = 0.0
        msg.pos_des[i] = 0.0
        msg.acc_des[i] = 0.0
        msg.acc_des[i + 3] = 0.0
        msg.foot_pose[i] = 0.0
        msg.ctrl_point[i] = 0.0
    for i in range(2):
        msg.step_height[i] = 0.0
    msg.value = 0
    msg.contact = 15
    Ctrl.Send_cmd(msg)

    heartbeat_count = int(duration_s / 0.2)
    for _ in range(heartbeat_count):
        Ctrl.Send_cmd(msg)
        time.sleep(0.2)

    if os.path.exists(full_params_file):
        os.remove(full_params_file)


# ================================================================
# 方案 B: mode=11 + gait_id=110 + duration=0 (周期步态)
# ================================================================

def test_plan_b(Ctrl, duration_s=15.0):
    """
    方案 B: 发完步态文件后，用 mode=11 (LOCOMOTION) + gait_id=110 + duration=0，
    尝试将自定义步态当作周期步态持续运行。
    需要传入 body_vel_des, pos_des 等参数（复用 Gait_Params 的映射）。
    """
    print(">>> [方案 B] mode=11 + gait_id=110 + duration=0 (周期步态)")

    full_params_file = send_gait_files()

    # 读取步态参数，取第一个 step 的参数作为 locomotion 命令参数
    params_file = os.path.join(GAIT_DIR, 'Gait_Params_low_stance.toml')
    params = toml.load(params_file)
    first_param = params['step'][0]

    msg = robot_control_cmd_lcmt()

    # 1) 站立
    print(">>> [B] 站立...")
    msg.mode = 12
    msg.gait_id = 0
    msg.life_count += 1
    Ctrl.Send_cmd(msg)
    Ctrl.Wait_finish(12, 0)
    time.sleep(1.0)

    # 2) mode=11 + gait_id=110, 从 Gait_Params 读参数
    print(f">>> [B] 低姿步态执行中 (mode=11周期), 持续 {duration_s} 秒...")
    msg.mode = 11
    msg.gait_id = 110
    msg.duration = 0
    msg.life_count += 1
    msg.vel_des = first_param['body_vel_des']
    msg.rpy_des = first_param['body_pos_des'][0:3]
    msg.pos_des = first_param['body_pos_des'][3:6]
    msg.acc_des = first_param['weight']
    msg.step_height[0] = math.ceil(first_param['step_height'][0] * 1e3) + math.ceil(first_param['step_height'][1] * 1e3) * 1e3
    msg.step_height[1] = math.ceil(first_param['step_height'][2] * 1e3) + math.ceil(first_param['step_height'][3] * 1e3) * 1e3
    msg.foot_pose[0:2] = first_param['landing_pos_des'][0:2]
    msg.foot_pose[2:4] = first_param['landing_pos_des'][3:5]
    msg.foot_pose[4:6] = first_param['landing_pos_des'][6:8]
    msg.ctrl_point[0:2] = first_param['landing_pos_des'][9:11]
    msg.ctrl_point[2] = first_param['mu']
    msg.value = first_param['use_mpc_traj']
    msg.contact = math.floor(first_param['landing_gain'] * 1e1)
    Ctrl.Send_cmd(msg)

    heartbeat_count = int(duration_s / 0.2)
    for _ in range(heartbeat_count):
        Ctrl.Send_cmd(msg)
        time.sleep(0.2)

    if os.path.exists(full_params_file):
        os.remove(full_params_file)


# ================================================================
# 通用执行框架
# ================================================================

PLANS = {'C': test_plan_c, 'A': test_plan_a, 'B': test_plan_b}

def run_plan(plan_id, duration_s=15.0):
    plan_func = PLANS.get(plan_id.upper())
    if plan_func is None:
        print(f"未知方案: {plan_id}，可选: C, A, B")
        return

    print(f"\n{'='*60}")
    print(f"  测试方案 {plan_id.upper()} — 低姿步态持续 {duration_s} 秒")
    print(f"{'='*60}")

    Ctrl = Robot_Ctrl()
    Ctrl.run()
    msg = robot_control_cmd_lcmt()

    try:
        plan_func(Ctrl, duration_s)
        print(f">>> 低姿步态执行完成")

        time.sleep(1.0)

        # 恢复站立
        print(">>> 恢复站立...")
        msg.mode = 12
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        Ctrl.Wait_finish(12, 0)
        time.sleep(1.0)

        # 趴下
        print(">>> 趴下...")
        msg.mode = 7
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        Ctrl.Wait_finish(7, 0)

        print(f">>> 方案 {plan_id.upper()} 测试完成\n")

    except KeyboardInterrupt:
        print("\n中断测试")
        msg.mode = 7
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)

    Ctrl.quit()


def main():
    plan = sys.argv[1] if len(sys.argv) > 1 else 'C'
    run_plan(plan, duration_s=15.0)
    sys.exit()


if __name__ == '__main__':
    main()