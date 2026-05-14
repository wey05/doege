"""
grq/monitor_ground_truth.py - 实时监控机器狗的仿真真实数据
仿照 wyx/monitor_ground_truth.py 编写
"""
import lcm
import sys
import time
import math
from threading import Thread, Lock

sys.path.insert(0, '/home/cyberdog_sim/src/cyberdog_locomotion/common/lcm_type/lcm')
from simulator_lcmt import simulator_lcmt


class GroundTruthMonitor(object):

    def __init__(self):
        self.lc = lcm.LCM("udpm://239.255.76.67:7667?ttl=255")
        self.lc.subscribe("simulator_state", self._msg_handler)

        self.position = [0.0, 0.0, 0.0]
        self.quaternion = [1.0, 0.0, 0.0, 0.0]
        self.rpy = [0.0, 0.0, 0.0]
        self.yaw = 0.0
        self.velocity = [0.0, 0.0, 0.0]
        self.velocity_body = [0.0, 0.0, 0.0]
        self.sim_time = 0.0
        self.timesteps = 0

        self.data_lock = Lock()
        self.running = True
        self.msg_count = 0
        self.last_time = time.time()

    @staticmethod
    def _yaw_from_quat(quat):
        w, x, y, z = quat
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def _msg_handler(self, channel, data):
        msg = simulator_lcmt.decode(data)
        with self.data_lock:
            self.position = list(msg.p)
            self.quaternion = list(msg.quat)
            self.rpy = list(msg.rpy)
            self.yaw = self._yaw_from_quat(self.quaternion)
            self.velocity = list(msg.v)
            self.velocity_body = list(msg.vb)
            self.sim_time = msg.time
            self.timesteps = msg.timesteps
            self.msg_count += 1

    def start(self):
        print("=" * 70)
        print("Ground Truth Monitor (grq)")
        print("=" * 70)
        self.recv_thread = Thread(target=self._receive_loop)
        self.recv_thread.daemon = True
        self.recv_thread.start()
        try:
            self._display_loop()
        except KeyboardInterrupt:
            print("\n\nStopped")
            self.running = False

    def _receive_loop(self):
        while self.running:
            self.lc.handle_timeout(100)

    def _display_loop(self):
        freq = 0.0
        while self.running:
            with self.data_lock:
                pos = self.position.copy()
                rpy = self.rpy.copy()
                yaw_val = self.yaw
                vel = self.velocity.copy()
                sim_t = self.sim_time
                count = self.msg_count

            current_time = time.time()
            elapsed = current_time - self.last_time
            if elapsed >= 1.0:
                freq = count / elapsed
                self.last_time = current_time
                self.msg_count = 0

            roll_deg = math.degrees(rpy[0])
            pitch_deg = math.degrees(rpy[1])
            yaw_deg = math.degrees(yaw_val)

            print("\033[2J\033[H")
            print("=" * 70)
            print("Ground Truth Monitor (grq)")
            print("=" * 70)
            print("sim_time: %.3f s | freq: %.1f Hz" % (sim_t, freq))
            print("-" * 70)
            print("\nPosition (m):")
            print("  X: %+10.4f  (forward)" % pos[0])
            print("  Y: %+10.4f  (lateral)" % pos[1])
            print("  Z: %+10.4f  (height)" % pos[2])
            print("\nOrientation:")
            print("  Roll:  %+10.2f deg" % roll_deg)
            print("  Pitch: %+10.2f deg" % pitch_deg)
            print("  Yaw:   %+10.2f deg" % yaw_deg)
            print("\nVelocity (m/s):")
            print("  World: X=%+7.3f  Y=%+7.3f  Z=%+7.3f" % (vel[0], vel[1], vel[2]))
            print("\n" + "=" * 70)
            print("Ctrl+C to stop")
            time.sleep(0.05)

    def get_position(self):
        with self.data_lock:
            return self.position.copy()

    def get_position_xy(self):
        with self.data_lock:
            return (self.position[0], self.position[1])

    def get_yaw(self):
        with self.data_lock:
            return self.yaw

    def get_yaw_deg(self):
        with self.data_lock:
            return math.degrees(self.yaw)


def main():
    monitor = GroundTruthMonitor()
    monitor.start()


if __name__ == "__main__":
    main()
