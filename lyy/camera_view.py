import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

TOPICS = {
    'fisheye_R': '/fisheye_camera_r/image_raw',
    'fisheye_L': '/fisheye_camera_l/image_raw',
    'AI': '/AI_camera/image_raw',
    'RGB': '/rgb_camera_sensor/image_raw',
}

class CameraViewer(Node):
    def __init__(self):
        super().__init__('camera_viewer')
        self.bridge = CvBridge()
        qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.QoSReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.QoSHistoryPolicy.KEEP_LAST,
            depth=1)

        self.subs = {}
        for name, topic in TOPICS.items():
            self.subs[name] = self.create_subscription(
                Image, topic, lambda msg, n=name: self.callback(msg, n), qos)

    def callback(self, msg, name):
        try:
            cv2.imshow(name, self.bridge.imgmsg_to_cv2(msg, 'bgr8'))
            cv2.waitKey(1)
        except Exception:
            pass

rclpy.init()
node = CameraViewer()
print(f'订阅话题: {list(TOPICS.values())}')
print('按 Ctrl+C 退出')

while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.05)
