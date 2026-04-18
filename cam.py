#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import time


class RgbCameraViewer(Node):
    def __init__(self, topic="/rgb_camera_sensor/image_raw"):
        super().__init__("rgb_camera_viewer")
        self.topic = topic
        self.bridge = CvBridge()
        self.latest_image = None
        self.image_received = False

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(Image, self.topic, self.image_callback, qos)
        self.get_logger().info(f"已订阅相机话题: {self.topic}")

    def image_callback(self, msg):
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.image_received = True
        except Exception as e:
            self.get_logger().error(f"图像处理失败: {e}")

    def wait_for_first_frame(self, timeout_sec=15):
        self.get_logger().info("等待相机第一帧图像...")
        start = time.time()
        while rclpy.ok() and not self.image_received:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.time() - start > timeout_sec:
                self.get_logger().error(f"{timeout_sec} 秒内未收到图像，请检查话题名")
                return False
        self.get_logger().info("相机图像已就绪")
        return True


def main(args=None):
    rclpy.init(args=args)
    viewer = RgbCameraViewer()

    try:
        if not viewer.wait_for_first_frame():
            return

        while rclpy.ok():
            rclpy.spin_once(viewer, timeout_sec=0.01)
            if viewer.latest_image is not None:
                cv2.imshow("RGB Camera", viewer.latest_image)
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")):
                    break
    finally:
        viewer.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
