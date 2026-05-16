import time
import rclpy

from geometry_msgs.msg import Twist
from rclpy.node import Node


from std_msgs.msg import String


class SafetySupervisorNode(Node):
    def __init__(self):
        super().__init__('safety_supervisor_node')
        self.declare_parameter('safety_stop_timeout_sec', 0.50)
        self.timeout = float(self.get_parameter('safety_stop_timeout_sec').value)
        self.last_cmd_t = time.monotonic()
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/safety/status', 10)
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.timer = self.create_timer(0.05, self.check)
        self.stopped = False

    def cmd_cb(self, msg: Twist):
        if abs(msg.linear.x) > 1e-4 or abs(msg.angular.z) > 1e-4:
            self.last_cmd_t = time.monotonic()
            self.stopped = False

    def check(self):
        if time.monotonic() - self.last_cmd_t > self.timeout and not self.stopped:
            stop = Twist()
            self.cmd_pub.publish(stop)
            st = String()
            st.data = 'SAFETY_STOP: command timeout'
            self.status_pub.publish(st)
            self.stopped = True


def main(args=None):
    rclpy.init(args=args)
    node = SafetySupervisorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
