#!/usr/bin/env python3
"""
doge_step5.py - 第五赛段（独木桥）识别驱动版本

阶段流程：
    APPROACH -> CLIMB_BRIDGE -> ON_BRIDGE -> FORCE_LEFT_TURN -> PRE_JUMP -> JUMP_DOWN -> DONE

设计要点：
  1) 使用八邻域追踪黄色边界进行桥面中线控制。
  2) 上桥阶段提高抬腿高度，桥面阶段改慢速稳定步态(gait_id=27)。
  3) 根据桥面黑色区域变化 + 桥上最短行进时间触发终点前跳下。
"""

import os
import sys
import time
from threading import Lock

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(CURRENT_DIR)
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

import cv2
import numpy as np
import rclpy

from doge_base import DogeBase, stand_up, robot_control_cmd_lcmt
from eight_neighbor_tracker import EightNeighborTracker


class Stage5BridgeNavigator(DogeBase):
    def __init__(self):
        super().__init__(node_name='doge_step5_navigator', camera_topic='/rgb_camera_sensor/image_raw')

        self.tracker = EightNeighborTracker(
            image_width=640,
            image_height=480,
            color_lower=np.array([20, 80, 80]),
            color_upper=np.array([35, 255, 255]),
        )
        self.tracker.Kp_lateral = 0.0025
        self.tracker.Kp_heading = 1.9
        self.tracker.Kd_heading = 0.35
        self.tracker.Kp_curve = 0.08

        self.state = 'APPROACH'
        self.state_start_time = time.time()
        self.last_control_time = time.time()
        self.mission_done = False

        self.track_result = None
        self.black_ratio = 0.0
        self.bridge_detect_frames = 0
        self.end_marker_frames = 0
        self.track_lock = Lock()

        self.last_good_steer = 0.0
        self.lost_line_frames = 0
        
        self.bridge_travel_m = 0.0
        self.junction_turn_done = False

        # 里程控制转向（交界处缺黄线保底策略）
        self.junction_dist_trigger_m = 5.09
        self.junction2_dist_trigger_m = 3.70  # 第二个弯道的触发距离（需要根据倾斜桥段长度微调）
        self.junction2_turn_done = False
        self.force_turn_duration_s = 3.0
        self.force_turn_wz = 0.55
        self.force_turn_duration_s_right = 3.0  # 第二个弯道的转向时长（如果转向角度不够可以调大这个或下面的角速度）
        self.force_turn_wz_right = -0.65  # 第二个弯道是右转，调大角速度加强转向
        self.force_turn_vx = 0.00  # 原地转向，不往前拱

        # 可调参数：实测时主要改这组
        self.approach_speed = 0.16
        self.bridge_speed = 0.12
        self.climb_speed = 0.10
        self.pre_jump_speed = 0.07

        # 倾斜桥面抗侧滑补偿（抵抗因为侧坡导致的重力滑移和车身偏航打转）
        self.base_bridge_roll = 0.0
        self.bridge_vy_comp = 0.03  # 独木桥第二段的侧向平移速度（负为右，正为左，视滑落方向调节）
        self.max_bridge_roll_comp = 0.05

        self.min_bridge_time_before_jump = 8.0
        self.jump_forward_time = 0.95

        self.control_timer = self.create_timer(0.05, self.control_loop)

        cv2.namedWindow('Stage5 Camera View', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Stage5 Camera View', 640, 480)

    def _change_state(self, new_state):
        if self.state != new_state:
            self.get_logger().info(f'=== 状态切换: {self.state} -> {new_state} ===')
            self.state = new_state
            self.state_start_time = time.time()
            self.lost_line_frames = 0

            if new_state == 'CLIMB_BRIDGE':
                self.bridge_travel_m = 0.0
                self.junction_turn_done = False

    def image_callback(self, msg):
        if not self.running:
            return

        try:
            img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.latest_image = img.copy()
            self.image_received = True

            tr = self.tracker.process_frame(img)
            
            # 使用原先的黑色桥面跳下判断区域
            black_ratio = self._estimate_bridge_black_features(img)

            with self.track_lock:
                self.track_result = tr
                self.black_ratio = black_ratio

                if black_ratio > 0.18:
                    self.bridge_detect_frames += 1
                else:
                    self.bridge_detect_frames = max(0, self.bridge_detect_frames - 1)

                # 终点前下桥区域通常会出现黑桥区域快速减少
                if black_ratio < 0.08 and self.state in ('ON_BRIDGE', 'PRE_JUMP'):
                    self.end_marker_frames += 1
                else:
                    self.end_marker_frames = max(0, self.end_marker_frames - 1)

            dbg = tr['debug_image'].copy()
            info = [
                f'State: {self.state}',
                f"conf={tr['confidence']:.2f} steer={tr['steer']:+.3f}",
                f'black_ratio={black_ratio:.3f}',
                f'travel_m={self.bridge_travel_m:.2f} turn={self.junction_turn_done}',
                f'bridge_frames={self.bridge_detect_frames} end={self.end_marker_frames}',
                f'lost_line={self.lost_line_frames}',
            ]
            for i, txt in enumerate(info):
                cv2.putText(dbg, txt, (10, 25 + i * 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            cv2.imshow('Stage5 Camera View', dbg)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(f'图像处理失败: {str(e)}')

    def _estimate_bridge_black_features(self, img):
        resized = cv2.resize(img, (640, 480))
        hsv = cv2.cvtColor(resized, cv2.COLOR_BGR2HSV)
        # 底部ROI更能反映是否在黑色桥面，对于转向略微看远一点
        roi = hsv[250:470, :]

        # 黑色区域: 低亮度 + 低饱和
        lower_black = np.array([0, 0, 0])
        upper_black = np.array([180, 80, 75])
        black_mask = cv2.inRange(roi, lower_black, upper_black)

        k = np.ones((5, 5), np.uint8)
        black_mask = cv2.morphologyEx(black_mask, cv2.MORPH_OPEN, k)
        black_mask = cv2.morphologyEx(black_mask, cv2.MORPH_CLOSE, k)

        black_ratio = float(np.count_nonzero(black_mask)) / float(black_mask.size)
        return black_ratio

    def _send_motion(self, vx, wz, vy=0.0, gait_id=27, step_h=(0.06, 0.06), rpy=(-0.06, -0.10, 0.0)):
        self.lcm_msg.mode = 11
        self.lcm_msg.gait_id = gait_id
        self.lcm_msg.vel_des = [float(vx), float(vy), float(wz)]
        self.lcm_msg.pos_des = [0.0, 0.0, 0.22]
        self.lcm_msg.step_height = [float(step_h[0]), float(step_h[1])]
        self.lcm_msg.rpy_des = [float(rpy[0]), float(rpy[1]), float(rpy[2])]
        self.lcm_msg.value = 2
        self.lcm_msg.life_count += 1
        self.lcm_ctrl.Send_cmd(self.lcm_msg)

    def _run_jump_down(self):
        self.get_logger().info('=== 执行下桥跳跃 ===')
        end_t = time.time() + self.jump_forward_time
        while time.time() < end_t and rclpy.ok():
            # 跳下阶段用 bound 增强越坎能力
            self._send_motion(0.32, 0.0, gait_id=7, step_h=(0.08, 0.08), rpy=(0.0, -0.08, 0.0))
            time.sleep(0.05)

        # 落地缓冲
        end_t = time.time() + 0.5
        while time.time() < end_t and rclpy.ok():
            self._send_motion(0.10, 0.0, gait_id=27, step_h=(0.05, 0.05), rpy=(0.0, -0.05, 0.0))
            time.sleep(0.05)

        self.stop()
        self.mission_done = True
        self._change_state('DONE')

    def control_loop(self):
        if not self.running or not self.image_received or self.mission_done:
            return

        with self.track_lock:
            tr = self.track_result
            black_ratio = self.black_ratio
            bridge_frames = self.bridge_detect_frames
            end_frames = self.end_marker_frames

        if tr is None:
            return

        conf = tr['confidence']
        steer = float(np.clip(tr['steer'], -0.22, 0.22))

        if conf > 0.12:
            self.last_good_steer = steer
            self.lost_line_frames = 0
        else:
            self.lost_line_frames += 1
            steer = float(np.clip(self.last_good_steer * 0.8, -0.18, 0.18))

        # 倾斜桥面补偿：动态roll补偿 + 转向补偿
        roll_comp = -np.sign(steer) * min(self.max_bridge_roll_comp, abs(steer) * 0.35)
        roll_cmd = np.clip(self.base_bridge_roll + roll_comp, -0.08, 0.08)
        
        # 侧坡打滑补偿（蟹行）：仅在通过第一个弯道后，且未到达第二个弯道前（即第二段倾斜桥面）才开启蟹行
        vy_cmd = 0.03 if (self.junction_turn_done and not self.junction2_turn_done and self.state == 'ON_BRIDGE') else 0.0

        elapsed = time.time() - self.state_start_time
        now = time.time()
        dt = max(0.0, min(0.2, now - self.last_control_time))
        self.last_control_time = now

        if self.state == 'APPROACH':
            self._send_motion(self.approach_speed, steer, gait_id=27, step_h=(0.07, 0.07), rpy=(roll_cmd, -0.10, 0.0))

            if bridge_frames >= 8:
                self._change_state('CLIMB_BRIDGE')

        elif self.state == 'CLIMB_BRIDGE':
            self._send_motion(self.climb_speed, steer * 0.7, gait_id=27, step_h=(0.20, 0.20), rpy=(roll_cmd, -0.14, 0.0))
            self.bridge_travel_m += self.climb_speed * dt

            if elapsed > 2.2:
                self._change_state('ON_BRIDGE')

        elif self.state == 'ON_BRIDGE':
            speed = self.bridge_speed * (1.0 - min(0.45, abs(tr['heading_error']) / 45.0 + abs(tr['curvature']) * 30.0))
            speed = float(np.clip(speed, 0.08, 0.16))
            if self.lost_line_frames > 8:
                speed = 0.08

            self.bridge_travel_m += speed * dt

            # 完全根据里程进行死区盲眼左转
            if (not self.junction_turn_done) and self.bridge_travel_m >= self.junction_dist_trigger_m:
                self._change_state('FORCE_LEFT_TURN')
                return

            # 第二个弯道同样采用里程触发盲猜转弯
            if self.junction_turn_done and (not self.junction2_turn_done) and self.bridge_travel_m >= self.junction2_dist_trigger_m:
                self._change_state('FORCE_RIGHT_TURN_2')
                return

            self._send_motion(speed, steer, vy=vy_cmd, gait_id=27, step_h=(0.05, 0.05), rpy=(roll_cmd, -0.08, 0.0))

            # 终点触发：已在桥上足够久，且检测到黑桥区域明显减少
            if elapsed > self.min_bridge_time_before_jump and end_frames >= 6:
                self._change_state('PRE_JUMP')

        elif self.state == 'FORCE_LEFT_TURN':
            self._send_motion(self.force_turn_vx, self.force_turn_wz, vy=0.0, gait_id=27, step_h=(0.05, 0.05), rpy=(-0.02, -0.08, 0.0))
            
            if elapsed > self.force_turn_duration_s:
                self.junction_turn_done = True
                self.bridge_travel_m = 0.0  # **清零里程**，开始为第二段倾斜桥面测距！
                self._change_state('ON_BRIDGE')
                return

        elif self.state == 'FORCE_RIGHT_TURN_2':
            self._send_motion(self.force_turn_vx, self.force_turn_wz_right, vy=0.0, gait_id=27, step_h=(0.05, 0.05), rpy=(-0.02, -0.08, 0.0))
            
            if elapsed > self.force_turn_duration_s_right:
                self.junction2_turn_done = True
                self.bridge_travel_m = 0.0
                self._change_state('ON_BRIDGE')
                return

        elif self.state == 'PRE_JUMP':
            self._send_motion(self.pre_jump_speed, steer * 0.4, gait_id=27, step_h=(0.05, 0.05), rpy=(roll_cmd, -0.05, 0.0))
            self.bridge_travel_m += self.pre_jump_speed * dt

            if elapsed > 0.8 or black_ratio < 0.05:
                self._change_state('JUMP_DOWN')

        elif self.state == 'JUMP_DOWN':
            self._run_jump_down()
            return

        if self.get_clock().now().nanoseconds % int(1e9) < 50000000:
            self.get_logger().info(
                f'[{self.state}] conf={conf:.2f} steer={steer:+.3f} '
                f'black={black_ratio:.3f} lost={self.lost_line_frames}'
            )


def main(args=None):
    rclpy.init(args=args)
    nav = Stage5BridgeNavigator()
    msg = robot_control_cmd_lcmt()

    try:
        nav.connect_camera(callback=nav.image_callback)
        if not nav.wait_for_image():
            return

        nav.get_logger().info('=== 站立 ===')
        stand_up(nav.lcm_ctrl, msg)
        time.sleep(1.0)

        nav.get_logger().info('=== 第五赛段开始：上桥与独木桥循迹 ===')
        while rclpy.ok() and not nav.mission_done:
            rclpy.spin_once(nav, timeout_sec=0.01)

        nav.get_logger().info('=== 第五赛段完成 ===')

    except KeyboardInterrupt:
        nav.get_logger().info('用户中断')
    finally:
        nav.shutdown()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
