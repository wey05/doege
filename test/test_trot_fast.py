#!/usr/bin/env python3
"""
test_trot_fast.py — 测试小跑前进 (mode=11, gait_id=10, kTrotFast)
最大前进速度 1.6m/s，跑动距离 5m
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

    speed = 1.6       # 最大前进速度 m/s
    distance = 5.0    # 目标距离 m
    duration = distance / speed  # 5 / 1.6 ≈ 3.125s

    try:
        print(">>> 正在站立...")
        msg.mode = 12
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        Ctrl.Wait_finish(12, 0)
        time.sleep(1.0)

        print(f">>> 小跑前进 {distance}m, 速度 {speed}m/s, 预计耗时 {duration:.1f}s...")
        msg.mode = 11
        msg.gait_id = 10
        msg.vel_des = [speed, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.28]
        msg.step_height = [0.06, 0.06]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.duration = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(duration)

        print(">>> 停止...")
        msg.mode = 11
        msg.gait_id = 10
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(1.0)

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
