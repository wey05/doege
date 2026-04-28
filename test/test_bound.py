#!/usr/bin/env python3
"""
test_bound.py — 测试四足跳跑功能 (mode=11, gait_id=7, kBound)
参考: https://miroboticslab.github.io/blogs/#/cn/cyberdog_loco_cn
  vel_des: x(1.6) y(1.6) yaw(2.5) m/s
  step_height: 0~0.06m
  pos_des[2]: 0.1~0.32m
"""
import lcm
import sys
import time
from threading import Thread, Lock

sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')
from robot_control_cmd_lcmt import robot_control_cmd_lcmt
from robot_control_response_lcmt import robot_control_response_lcmt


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


def main():
    Ctrl = Robot_Ctrl()
    Ctrl.run()
    msg = robot_control_cmd_lcmt()

    try:
        # 1. 恢复站立 (mode=12)
        print(">>> 正在站立...")
        msg.mode = 12
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        Ctrl.Wait_finish(12, 0)
        time.sleep(1.0)

        # 2. 低速跳跑热身 (mode=11, gait_id=7 kBound)
        print(">>> 低速跳跑 2秒...")
        msg.mode = 11
        msg.gait_id = 7
        msg.vel_des = [0.5, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(2.0)

        # 3. 中速跳跑 (vel=1.0 m/s)
        print(">>> 中速跳跑 2秒...")
        msg.mode = 11
        msg.gait_id = 7
        msg.vel_des = [1.0, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(2.0)

        # 4. 最大速度跳跑 (vel=1.6 m/s)
        print(">>> 最大速度跳跑 3秒 (vx=1.6 m/s)...")
        msg.mode = 11
        msg.gait_id = 7
        msg.vel_des = [1.6, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(3.0)

        # 5. 最大速度 + 转向 (vx=1.2, yaw=1.0)
        print(">>> 快速跳跑转弯 2秒...")
        msg.mode = 11
        msg.gait_id = 7
        msg.vel_des = [1.2, 0.0, 1.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(2.0)

        # 6. 减速停止
        print(">>> 减速停止...")
        msg.mode = 11
        msg.gait_id = 7
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(1.0)

        # 7. 趴下 (mode=7 PureDamper)
        print(">>> 趴下...")
        msg.mode = 7
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        Ctrl.Wait_finish(7, 0)

        print(">>> 测试完成")

    except KeyboardInterrupt:
        print("\n中断测试")
        msg.mode = 7
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)

    Ctrl.quit()
    sys.exit()


if __name__ == '__main__':
    main()
