import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('camera_width', 1280)
        self.declare_parameter('camera_height', 720)
        self.declare_parameter('camera_fps', 30)

        self.camera_index = int(self.get_parameter('camera_index').value)
        self.width = int(self.get_parameter('camera_width').value)
        self.height = int(self.get_parameter('camera_height').value)
        self.fps = int(self.get_parameter('camera_fps').value)

        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, '/camera/image_raw', 10)

        self.cap = cv2.VideoCapture(self.camera_index)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_FPS, self.fps)

        if not self.cap.isOpened():
            raise RuntimeError(f'Unable to open camera index {self.camera_index}')

        self.timer = self.create_timer(1.0 / max(1, self.fps), self.capture_frame)
        self.get_logger().info(f'Camera started: index={self.camera_index}, {self.width}x{self.height}@{self.fps}')

    def capture_frame(self):
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.get_logger().warning('Camera frame read failed')
            return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_link'
        self.publisher.publish(msg)

    def destroy_node(self):
        if hasattr(self, 'cap') and self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
