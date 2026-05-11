#!/usr/bin/env python3
"""
test_change.py — 变换步态综合测试: 小跑 → 低姿匍匐7秒 → 小跑

基于 test_low_stance_expand.py 的低姿扩展逻辑, 加入前后两段小跑,
实现 "快步小跑 → 低姿匍匐 → 站立再小跑" 的连续动作组合。

关键修复: 低姿匍匐前已经站立, 所以 Usergait_List 去掉初始站立步 (step1),
        让匍匐步态直接执行, 心跳时长精准匹配匍匐总耗时。

用法:
    python3 test_change.py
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

    def Wait_finish(self, mode, gait_id, timeout_s=30):
        t0 = time.time()
        while self.runing and time.time() - t0 < timeout_s:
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


# ================================================================
# 核心: 动态扩展步态文件
# ================================================================

MS_PER_CYCLE = 720
TMP_DIR = '/tmp/opencode'


def expand_gait_files(duration_s, speed=0.15):
    os.makedirs(TMP_DIR, exist_ok=True)

    src_params = os.path.join(GAIT_DIR, 'Gait_Params_low_stance.toml')
    src_def = os.path.join(GAIT_DIR, 'Gait_Def_low_stance.toml')

    params_tpl = toml.load(src_params)
    def_tpl = toml.load(src_def)

    param_a = copy.deepcopy(params_tpl['step'][0])
    param_b = copy.deepcopy(params_tpl['step'][1])
    param_a['body_vel_des'] = [speed, 0.0, 0.0]
    param_b['body_vel_des'] = [speed, 0.0, 0.0]

    cycle_sections = def_tpl['section'][0:4]

    target_ms = int(duration_s * 1000)
    cycles = math.ceil(target_ms / MS_PER_CYCLE)
    total_ms = cycles * MS_PER_CYCLE

    # ---- Gait_Params ----
    expanded_params = []
    for c in range(cycles):
        pa = copy.deepcopy(param_a)
        pb = copy.deepcopy(param_b)
        expanded_params.append(pa)
        expanded_params.append(pb)

    params_file = os.path.join(TMP_DIR, 'Gait_Params_low_stance_expanded.toml')
    with open(params_file, 'w') as f:
        f.write("# Gait Params\n")
        for step in expanded_params:
            f.write("\n[[step]]\n")
            for k, v in step.items():
                if isinstance(v, list):
                    f.write(f"{k} = {v}\n")
                elif isinstance(v, str):
                    f.write(f'{k} = "{v}"\n')
                elif isinstance(v, float):
                    f.write(f"{k} = {v}\n")
                else:
                    f.write(f"{k} = {v}\n")

    # ---- Gait_Def ----
    expanded_def = []
    for c in range(cycles):
        for sec in cycle_sections:
            expanded_def.append(copy.deepcopy(sec))

    def_file = os.path.join(TMP_DIR, 'Gait_Def_low_stance_expanded.toml')
    with open(def_file, 'w') as f:
        f.write("# Gait Def\n")
        for sec in expanded_def:
            f.write("\n[[section]]\n")
            f.write(f"contact  = {sec['contact']}\n")
            f.write(f"duration = {sec['duration']}\n")

    # ---- Usergait_List: 仅含匍匐 + 站立恢复 (无初始站立步, 因调用前已站好) ----
    list_out = {'step': [
        {'mode': 62, 'gait_id': 110, 'contact': 15, 'life_count': 0,
         'vel_des': [0.0, 0.0, 0.0], 'rpy_des': [0.0, 0.0, 0.0],
         'pos_des': [0.0, 0.0, 0.0],
         'acc_des': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
         'ctrl_point': [0.0, 0.0, 0.0], 'foot_pose': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
         'step_height': [0.0, 0.0], 'value': 0, 'duration': total_ms},
        {'mode': 12, 'gait_id': 0, 'contact': 0, 'life_count': 0,
         'vel_des': [0.0, 0.0, 0.0], 'rpy_des': [0.0, 0.0, 0.0],
         'pos_des': [0.0, 0.0, 0.0],
         'acc_des': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
         'ctrl_point': [0.0, 0.0, 0.0], 'foot_pose': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
         'step_height': [0.0, 0.0], 'value': 0, 'duration': 5000},
    ]}
    list_file = os.path.join(TMP_DIR, 'Usergait_List_low_stance_expanded.toml')
    with open(list_file, 'w') as f:
        for step in list_out['step']:
            f.write("\n[[step]]\n")
            for k, v in step.items():
                if isinstance(v, list):
                    f.write(f"{k} = {v}\n")
                else:
                    f.write(f"{k} = {v}\n")

    return params_file, def_file, list_file, total_ms, cycles


def send_expanded_gait(Ctrl, duration_s, speed=0.15):
    params_file, def_file, list_file, total_ms, cycles = expand_gait_files(duration_s, speed)

    print(f"  目标时长: {duration_s}s → 生成 {cycles} 轮循环, 总参数时长 {total_ms}ms")

    lcm_usergait = lcm.LCM("udpm://239.255.76.67:7671?ttl=255")
    usergait_msg = file_send_lcmt()

    # 1. 映射参数
    steps = toml.load(params_file)
    full_steps = map_params_to_cmd(steps)

    full_params_file = os.path.join(TMP_DIR, 'Gait_Params_low_stance_full.toml')
    with open(full_params_file, 'w') as f:
        f.write("# Gait Params\n")
        f.writelines(toml.dumps(full_steps))

    # 2. 发送 Gait_Def
    with open(def_file, 'r') as f:
        usergait_msg.data = f.read()
    lcm_usergait.publish("user_gait_file", usergait_msg.encode())
    time.sleep(0.5)

    # 3. 发送 Gait_Params
    with open(full_params_file, 'r') as f:
        usergait_msg.data = f.read()
    lcm_usergait.publish("user_gait_file", usergait_msg.encode())
    time.sleep(0.1)

    # 4. 发送 Usergait_List: step1=低姿匍匐, step2=站立恢复
    list_steps = toml.load(list_file)
    msg = robot_control_cmd_lcmt()
    for step in list_steps['step']:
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

    # ---- Phase 1 心跳: mode=62 维持匍匐 ----
    print(f">>> 低姿匍匐中, 持续 {duration_s} 秒...")
    msg.mode = 62
    msg.gait_id = 110
    msg.duration = total_ms
    msg.contact = 15
    heartbeat_phase1 = int(total_ms / 200)
    for _ in range(heartbeat_phase1):
        Ctrl.Send_cmd(msg)
        time.sleep(0.2)

    # ---- Phase 2 心跳: mode=12 站立恢复 ----
    print(">>> 匍匐完成, 恢复站立...")
    msg.mode = 12
    msg.gait_id = 0
    msg.contact = 0
    msg.duration = 0
    for i in range(3):
        msg.vel_des[i] = 0.0
        msg.rpy_des[i] = 0.0
        msg.pos_des[i] = 0.0
    msg.life_count += 1
    Ctrl.Send_cmd(msg)
    Ctrl.Wait_finish(12, 0, timeout_s=15)

    for _ in range(15):
        Ctrl.Send_cmd(msg)
        time.sleep(0.2)

    for f in [params_file, def_file, list_file, full_params_file]:
        if os.path.exists(f):
            os.remove(f)


def main():
    TROT_SPEED = 1.0
    TROT1_DURATION = 3.0
    TROT2_DURATION = 3.0
    CRAWL_DURATION = 7

    print(f"\n{'='*60}")
    print(f"  变换步态综合测试:")
    print(f"  1. 快步小跑 {TROT1_DURATION}s ({TROT_SPEED} m/s)")
    print(f"  2. 低姿匍匐 {CRAWL_DURATION}s")
    print(f"  3. 站立后小跑 {TROT2_DURATION}s ({TROT_SPEED} m/s)")
    print(f"{'='*60}")

    Ctrl = Robot_Ctrl()
    Ctrl.run()
    msg = robot_control_cmd_lcmt()

    try:
        # ==================== 1. 站立 ====================
        print("\n>>> 站立...")
        msg.mode = 12
        msg.gait_id = 0
        msg.contact = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        Ctrl.Wait_finish(12, 0)
        time.sleep(1.0)

        # ==================== 2. 第一段快步小跑 ====================
        print(f">>> 第一段小跑前进, 速度 {TROT_SPEED}m/s, 持续 {TROT1_DURATION}s...")
        msg.mode = 11
        msg.gait_id = 10
        msg.vel_des = [TROT_SPEED, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(TROT1_DURATION)

        # ==================== 3. 停止小跑, 恢复站立 ====================
        print(">>> 停止小跑, 恢复站立...")
        msg.mode = 12
        msg.gait_id = 0
        msg.contact = 0
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        Ctrl.Wait_finish(12, 0)
        time.sleep(1.0)

        # ==================== 4. 低姿匍匐 ====================
        print(f"\n>>> 低姿匍匐 {CRAWL_DURATION} 秒...")
        send_expanded_gait(Ctrl, CRAWL_DURATION)
        print(">>> 低姿匍匐完成, 已恢复站立")

        # ==================== 5. 站立巩固 ====================
        print(">>> 站立巩固...")
        msg.mode = 12
        msg.gait_id = 0
        msg.contact = 0
        msg.duration = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(1.0)

        # ==================== 6. 第二段小跑 ====================
        print(f">>> 第二段小跑前进, 速度 {TROT_SPEED}m/s, 持续 {TROT2_DURATION}s...")
        msg.mode = 11
        msg.gait_id = 10
        msg.vel_des = [TROT_SPEED, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(TROT2_DURATION)

        print(">>> 停止小跑...")
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(1.0)

        # ==================== 7. 趴下 ====================
        print("\n>>> 趴下...")
        msg.mode = 7
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        Ctrl.Wait_finish(7, 0)

        print(f"\n>>> 测试完成 ({TROT_SPEED} m/s 小跑 {TROT1_DURATION}s → 低姿匍匐 {CRAWL_DURATION}s → 小跑 {TROT2_DURATION}s)\n")

    except KeyboardInterrupt:
        print("\n中断测试, 安全趴下...")
        msg.mode = 7
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)

    Ctrl.quit()
    sys.exit()


if __name__ == '__main__':
    main()
