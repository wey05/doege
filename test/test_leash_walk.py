#!/usr/bin/env python3
"""
test_leash_walk.py — 测试牵绳遛狗功能 (mode=11, gait_id=4, kPassiveTrot)
参考: https://miroboticslab.github.io/blogs/#/cn/cyberdog_loco_cn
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

        # 2. 牵绳遛狗慢速前进 (mode=11, gait_id=4 PassiveTrot)
        print(">>> 牵绳遛狗慢速前进 5秒 (mode=11, gait_id=4, vx=0.3)...")
        msg.mode = 11
        msg.gait_id = 4
        msg.vel_des = [0.3, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.25]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(5.0)

        # 3. 正常遛狗速度 (vx=0.5)
        print(">>> 牵绳遛狗正常速度 5秒 (vx=0.5)...")
        msg.mode = 11
        msg.gait_id = 4
        msg.vel_des = [0.5, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.25]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(5.0)

        # 4. 遛狗转弯 (vx=0.3, yaw=0.3)
        print(">>> 牵绳遛狗左转 3秒 (vx=0.3, yaw=0.3)...")
        msg.mode = 11
        msg.gait_id = 4
        msg.vel_des = [0.3, 0.0, 0.3]
        msg.pos_des = [0.0, 0.0, 0.25]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(3.0)

        # 5. 减速停止
        print(">>> 停止运动...")
        msg.mode = 11
        msg.gait_id = 4
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(1.0)

        # 6. 趴下 (mode=7 PureDamper)
        print(">>> 趴下...")
        msg.mode = 7
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        Ctrl.Wait_finish(7, 0)

        print(">>> 牵绳遛狗测试完成")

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
