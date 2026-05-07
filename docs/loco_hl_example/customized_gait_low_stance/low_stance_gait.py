#!/usr/bin/env python3
"""
low_stance_gait.py - 低姿步态自定义步态模块
基于 trot 对角步态模式，降低身体高度，弯曲腿部保持低姿运动
参考 mode=11, gait_id=3 (TROT_MEDIUM) 的运动模式

用法:
    from low_stance_gait import send_low_stance_gait
    send_low_stance_gait()  # 发送步态文件并执行
"""
import lcm
import sys
import os
import time
import toml
import copy
import math

sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')
from robot_control_cmd_lcmt import robot_control_cmd_lcmt
from file_send_lcmt import file_send_lcmt

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
GAIT_DIR = os.path.join(SCRIPT_DIR, 'customized_gait_low_stance')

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


def map_params_to_cmd(toml_params):
    """将 TOML 步态参数映射为 robot_control_cmd_lcmt 字段"""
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


def send_low_stance_gait(duration_s=15.0):
    """
    发送低姿步态并执行

    Args:
        duration_s: 步态执行持续时间 (秒)，默认 15 秒
    """
    lcm_cmd = lcm.LCM("udpm://239.255.76.67:7671?ttl=255")
    lcm_usergait = lcm.LCM("udpm://239.255.76.67:7671?ttl=255")
    usergait_msg = file_send_lcmt()
    cmd_msg = robot_control_cmd_lcmt()

    try:
        # 1. 读取并映射步态参数
        params_file = os.path.join(GAIT_DIR, 'Gait_Params_low_stance.toml')
        steps = toml.load(params_file)
        full_steps = map_params_to_cmd(steps)

        # 2. 写入映射后的完整参数文件
        full_params_file = os.path.join(GAIT_DIR, 'Gait_Params_low_stance_full.toml')
        f = open(full_params_file, 'w')
        f.write("# Gait Params\n")
        f.writelines(toml.dumps(full_steps))
        f.close()

        # 3. 发送步态定义文件
        def_file = os.path.join(GAIT_DIR, 'Gait_Def_low_stance.toml')
        file_obj_gait_def = open(def_file, 'r')
        usergait_msg.data = file_obj_gait_def.read()
        lcm_usergait.publish("user_gait_file", usergait_msg.encode())
        time.sleep(0.5)

        # 4. 发送步态参数文件
        file_obj_gait_params = open(full_params_file, 'r')
        usergait_msg.data = file_obj_gait_params.read()
        lcm_usergait.publish("user_gait_file", usergait_msg.encode())
        time.sleep(0.1)
        file_obj_gait_def.close()
        file_obj_gait_params.close()

        # 5. 按 Usergait_List 发送执行序列
        list_file = os.path.join(GAIT_DIR, 'Usergait_List_low_stance.toml')
        user_gait_list = open(list_file, 'r')
        list_steps = toml.load(user_gait_list)
        for step in list_steps['step']:
            cmd_msg.mode = step['mode']
            cmd_msg.value = step['value']
            cmd_msg.contact = step['contact']
            cmd_msg.gait_id = step['gait_id']
            cmd_msg.duration = step['duration']
            cmd_msg.life_count += 1
            for i in range(3):
                cmd_msg.vel_des[i] = step['vel_des'][i]
                cmd_msg.rpy_des[i] = step['rpy_des'][i]
                cmd_msg.pos_des[i] = step['pos_des'][i]
                cmd_msg.acc_des[i] = step['acc_des'][i]
                cmd_msg.acc_des[i + 3] = step['acc_des'][i + 3]
                cmd_msg.foot_pose[i] = step['foot_pose'][i]
                cmd_msg.ctrl_point[i] = step['ctrl_point'][i]
            for i in range(2):
                cmd_msg.step_height[i] = step['step_height'][i]
            lcm_cmd.publish("robot_control_cmd", cmd_msg.encode())
            time.sleep(0.1)
        user_gait_list.close()

        # 6. 心跳维持指定时长
        heartbeat_count = int(duration_s / 0.2)
        for _ in range(heartbeat_count):
            lcm_cmd.publish("robot_control_cmd", cmd_msg.encode())
            time.sleep(0.2)

    except KeyboardInterrupt:
        cmd_msg.mode = 7
        cmd_msg.gait_id = 0
        cmd_msg.duration = 0
        cmd_msg.life_count += 1
        lcm_cmd.publish("robot_control_cmd", cmd_msg.encode())
    finally:
        # 7. 清理临时文件
        full_params_file = os.path.join(GAIT_DIR, 'Gait_Params_low_stance_full.toml')
        if os.path.exists(full_params_file):
            os.remove(full_params_file)


if __name__ == '__main__':
    send_low_stance_gait()
