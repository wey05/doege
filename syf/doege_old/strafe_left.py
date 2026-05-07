#!/usr/bin/env python3
"""
strafe_left.py - 正常姿态横移，低姿态前进/后退
完全复用 main.py 的 Robot_Ctrl 和命令模式：发一次命令+心跳保活
"""
import sys
import time
from threading import Thread, Lock

sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')

import lcm
from robot_control_cmd_lcmt import robot_control_cmd_lcmt
from robot_control_response_lcmt import robot_control_response_lcmt

STRAFE_LEFT_DISTANCE = 3.2
STRAFE_SPEED = 0.15
FORWARD_DISTANCE = 4.8
BACKWARD_DISTANCE = 4.8
WALK_SPEED = 0.3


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
        self.gait_ok = self.rec_msg.gait_id

    def rec_responce(self):
        while self.runing:
            self.lc_r.handle()
            time.sleep(0.002)

    def Wait_finish(self, mode, gait_id):
        count = 0
        while self.runing and count < 2000:
            if self.mode_ok == mode and self.gait_ok == gait_id:
                return True
            else:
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
        # Step 1: Recovery Stand
        print("=== Step 1: Recovery Stand ===")
        msg.mode = 12
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        Ctrl.Wait_finish(12, 0)
        time.sleep(0.5)

        # Step 2: 正常姿态向左横移
        # 只发一次命令(duration=0持续模式)，心跳自动保活
        strafe_duration = STRAFE_LEFT_DISTANCE / STRAFE_SPEED
        print(f"=== Step 2: Strafe left {STRAFE_LEFT_DISTANCE}m ({strafe_duration:.1f}s) ===")
        msg.mode = 11
        msg.gait_id = 3
        msg.vel_des = [0.0, STRAFE_SPEED, 0.0]
        msg.rpy_des = [0.0, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.0]
        msg.step_height = [0.0, 0.0]
        msg.value = 2
        msg.duration = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(strafe_duration)

        # Step 3: Stop
        print("=== Step 3: Stop ===")
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(0.5)

        # Step 4: 低姿态前进
        forward_duration = FORWARD_DISTANCE / WALK_SPEED
        print(f"=== Step 4: Low pose forward {FORWARD_DISTANCE}m ({forward_duration:.1f}s) ===")
        msg.vel_des = [WALK_SPEED, 0.0, 0.0]
        msg.pos_des = [0.0, 0.0, 0.20]
        msg.rpy_des = [-0.2, -0.4, 0.0]
        msg.step_height = [0.12, 0.12]
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(forward_duration)

        # Step 5: Stop (低姿态)
        print("=== Step 5: Stop ===")
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(0.5)

        # Step 6: 低姿态后退
        backward_duration = BACKWARD_DISTANCE / WALK_SPEED
        print(f"=== Step 6: Low pose backward {BACKWARD_DISTANCE}m ({backward_duration:.1f}s) ===")
        msg.vel_des = [-WALK_SPEED, 0.0, 0.0]
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(backward_duration)

        # Step 7: Final stop
        print("=== Step 7: Done ===")
        msg.vel_des = [0.0, 0.0, 0.0]
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        time.sleep(0.5)

    except KeyboardInterrupt:
        msg.mode = 7
        msg.gait_id = 0
        msg.life_count += 1
        Ctrl.Send_cmd(msg)
        print("Interrupted")
    finally:
        Ctrl.quit()


if __name__ == '__main__':
    main()
