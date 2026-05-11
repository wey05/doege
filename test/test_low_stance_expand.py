#!/usr/bin/env python3
"""
test_low_stance_expand.py — 方案 D: 动态扩展 Gait_Params + Gait_Def 实现低姿持续行走

原理:
  原有自定义低姿步态中，Gait_Params 定义了 10 个参数步(每步 360ms)，Gait_Def 定义了 5 轮
  4-phase 循环(每轮 720ms)，总耗时 3600ms = 3.6s。参数步跑完后 controller 判定"完成"
  即退出低姿，这是低姿只能持续一会的根本原因。

  本方案不改执行逻辑,而是在发送前根据目标时长将参数步和步态定义成倍扩展:
  - 每轮 Gait_Def 循环(4 sections, 720ms) 对应 2 个参数步(720ms)
  - 要跑 N 秒: 生成 N*1000/720 轮循环

  扩展后的步态对 controller 来说就是一个"很长"的自定义步态，短时低姿效果不变，
  跑完后通过 Usergait_List 内置的第 3 步 (mode=12) 自动恢复站立。

  关键设计: 心跳分两段
  Phase 1: mode=62 — 维持步态运行,防 500ms LCM 超时
  Phase 2: mode=12 — 维持站立过程,防超时,引导 controller 完成 Usergait_List step 3

用法:
  python3 test_low_stance_expand.py 30    # 低姿持续 30 秒
  python3 test_low_stance_expand.py 15    # 低姿持续 15 秒 (默认)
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

MS_PER_CYCLE = 720          # 一轮 Gait_Def 循环 = 4 sections × 6×30ms = 720ms
SECTION_DURATION = 6        # Gait_Def 中每个 section 的 time_unit 数
SECTION_TIME_UNIT_MS = 30   # Gait_Def 每单位 = 30ms

EXPANDED_DIR = os.path.join(GAIT_DIR, 'expanded')
TMP_DIR = '/tmp/opencode'


def expand_gait_files(duration_s, speed=0.15):
    """
    根据目标时长扩展 Gait_Params 和 Gait_Def。

    Gait_Params: 原 10 步 (5 对, 每对 720ms), 两种模式交替:
      - A 型: FR+RL 对角 (step_height=[0.025,0.01,0.01,0.025])
      - B 型: FL+RR 对角 (step_height=[0.01,0.025,0.025,0.01])

    Gait_Def: 原 5 轮 × 4 sections (每 section 6×30ms=180ms), 每轮 720ms:
      - Section 1: all stance    [1,1,1,1], 6
      - Section 2: FR+RL swing   [0,1,1,0], 6
      - Section 3: all stance    [1,1,1,1], 6
      - Section 4: FL+RR swing   [1,0,0,1], 6

    Args:
        duration_s: 目标持续时间 (秒)
        speed: 前进步态速度 m/s (body_vel_des[0])

    返回: (params_file, def_file, list_file, total_ms, cycles)
    """
    os.makedirs(TMP_DIR, exist_ok=True)

    # ---- 读取模板 ----
    src_params = os.path.join(GAIT_DIR, 'Gait_Params_low_stance.toml')
    src_def = os.path.join(GAIT_DIR, 'Gait_Def_low_stance.toml')

    params_tpl = toml.load(src_params)                       # 含 10 个 step
    def_tpl = toml.load(src_def)                             # 含 20 个 section

    # ---- 提取模板单元 ----
    param_a = copy.deepcopy(params_tpl['step'][0])   # FR+RL 对角
    param_b = copy.deepcopy(params_tpl['step'][1])   # FL+RR 对角
    param_a['body_vel_des'] = [speed, 0.0, 0.0]
    param_b['body_vel_des'] = [speed, 0.0, 0.0]

    cycle_sections = def_tpl['section'][0:4]  # 一轮循环的 4 个 section

    # ---- 计算需要多少轮循环 ----
    target_ms = int(duration_s * 1000)
    cycles = math.ceil(target_ms / MS_PER_CYCLE)
    total_ms = cycles * MS_PER_CYCLE

    # ---- 生成扩展后的 Gait_Params ----
    expanded_params = []
    for c in range(cycles):
        pa = copy.deepcopy(param_a)
        pb = copy.deepcopy(param_b)
        expanded_params.append(pa)
        expanded_params.append(pb)

    params_out = {'step': expanded_params}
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

    # ---- 生成扩展后的 Gait_Def ----
    expanded_def = []
    for c in range(cycles):
        for sec in cycle_sections:
            expanded_def.append(copy.deepcopy(sec))

    def_out = {'section': expanded_def}
    def_file = os.path.join(TMP_DIR, 'Gait_Def_low_stance_expanded.toml')
    with open(def_file, 'w') as f:
        f.write("# Gait Def\n")
        for sec in expanded_def:
            f.write("\n[[section]]\n")
            f.write(f"contact  = {sec['contact']}\n")
            f.write(f"duration = {sec['duration']}\n")

    # ---- 生成扩展后的 Usergait_List ----
    list_out = {'step': [
        {'mode': 12, 'gait_id': 0, 'contact': 0, 'life_count': 0,
         'vel_des': [0.0, 0.0, 0.0], 'rpy_des': [0.0, 0.0, 0.0],
         'pos_des': [0.0, 0.0, 0.0],
         'acc_des': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
         'ctrl_point': [0.0, 0.0, 0.0], 'foot_pose': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
         'step_height': [0.0, 0.0], 'value': 0, 'duration': 5000},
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
        {'mode': 7, 'gait_id': 0, 'contact': 0, 'life_count': 0,
         'vel_des': [0.0, 0.0, 0.0], 'rpy_des': [0.0, 0.0, 0.0],
         'pos_des': [0.0, 0.0, 0.0],
         'acc_des': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
         'ctrl_point': [0.0, 0.0, 0.0], 'foot_pose': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
         'step_height': [0.0, 0.0], 'value': 0, 'duration': 4000},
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


# ================================================================
# 发送步态并执行 (复用 test_low_stance.py 的逻辑, 修复心跳 bug)
# ================================================================

def send_expanded_gait(Ctrl, duration_s, speed=0.15):
    """
    加载扩展后的步态文件并执行。

    流程:
      1. 发送 Gait_Def + Gait_Params 文件
      2. 发送 Usergait_List 全部 3 步 (站立→步态→站立)
      3. Phase 1 心跳: mode=62 维持步态 (防 500ms LCM 超时)
      4. Phase 2 心跳: mode=12 维持站立过渡 (防超时, 引导完成 step 3)
      5. 返回时机器人已站稳

    Args:
        Ctrl: Robot_Ctrl 实例
        duration_s: 持续时间 (秒)
        speed: 前进速度 m/s (body_vel_des[0])
    """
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

    # 2. 发送步态定义文件
    with open(def_file, 'r') as f:
        usergait_msg.data = f.read()
    lcm_usergait.publish("user_gait_file", usergait_msg.encode())
    time.sleep(0.5)

    # 3. 发送步态参数文件
    with open(full_params_file, 'r') as f:
        usergait_msg.data = f.read()
    lcm_usergait.publish("user_gait_file", usergait_msg.encode())
    time.sleep(0.1)

    # 4. 发送 Usergait_List 全部 3 步 (站立→步态→站立)
    #    step 1: mode=12, dur=5000        (站起)
    #    step 2: mode=62, dur=total_ms     (低姿步态, 精确匹配参数时长)
    #    step 3: mode=12, dur=5000         (自动恢复站立)
    list_steps = toml.load(list_file)
    msg = robot_control_cmd_lcmt()
    steps_to_send = list_steps['step'][:3]       # 前 3 步: 站立→步态→站立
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

    # ---- Phase 1 心跳: mode=62 维持步态运行 ----
    print(f">>> 低姿步态运行中, 持续 {duration_s} 秒...")
    msg.mode = 62
    msg.gait_id = 110
    msg.duration = total_ms
    heartbeat_phase1 = int(total_ms / 200)       # total_ms 毫秒 / 200ms 间隔
    for _ in range(heartbeat_phase1):
        Ctrl.Send_cmd(msg)
        time.sleep(0.2)

    # ---- Phase 2 心跳: mode=12 维持站立过渡 (防 LCM 超时) ----
    # 步态参数跑完后 controller 自动切到 Usergait_List step 3 (mode=12 站立)
    # 此时发 mode=12 心跳: 防止 500ms 超时 → 趴下保护
    print(">>> 步态完成, 等待恢复站立...")
    msg.mode = 12
    msg.gait_id = 0
    msg.duration = 0
    for i in range(3):
        msg.vel_des[i] = 0.0
        msg.rpy_des[i] = 0.0
        msg.pos_des[i] = 0.0
    msg.life_count += 1
    Ctrl.Send_cmd(msg)
    Ctrl.Wait_finish(12, 0, timeout_s=15)

    # Phase 2 心跳: 持续发 mode=12 直到站稳
    for _ in range(15):
        Ctrl.Send_cmd(msg)
        time.sleep(0.2)

    # 6. 清理临时文件
    for f in [params_file, def_file, list_file, full_params_file]:
        if os.path.exists(f):
            os.remove(f)


def main():
    duration_s = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0
    if duration_s < 3.0:
        print("最小 3 秒")
        duration_s = 3.0

    print(f"\n{'='*60}")
    print(f"  方案 D: 动态扩展步态 — 低姿持续 {duration_s} 秒")
    print(f"{'='*60}")

    Ctrl = Robot_Ctrl()
    Ctrl.run()
    msg = robot_control_cmd_lcmt()

    try:
        # 1. 站立
        print(">>> 站立...")
        msg.mode = 12
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        Ctrl.Wait_finish(12, 0)
        time.sleep(1.0)

        # 2. 扩展步态并执行 (含自动恢复站立)
        send_expanded_gait(Ctrl, duration_s)
        print(">>> 低姿步态执行完成, 已恢复站立")

        # 3. 趴下
        print(">>> 趴下...")
        msg.mode = 7
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        Ctrl.Wait_finish(7, 0)

        print(f">>> 测试完成 ({duration_s}s 低姿成功)\n")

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