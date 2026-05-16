import rclpy
from geometry_msgs.msg import Twist


from rclpy.node import Node
from std_msgs.msg import String, Float32

from .messages import TargetState
from .utils import clamp, slew


class NavigationNode(Node):
    def __init__(self):
        super().__init__('navigation_node')
        self.declare_parameter('desired_bbox_height_ratio', 0.38)
        self.declare_parameter('max_linear_velocity', 0.45)
        self.declare_parameter('max_angular_velocity', 1.20)
        self.declare_parameter('kp_distance', 0.90)
        self.declare_parameter('kp_heading', 0.0045)
        self.declare_parameter('velocity_slew_rate', 0.08)
        self.declare_parameter('angular_slew_rate', 0.18)
        self.declare_parameter('image_center_deadband_px', 35)

        self.desired_ratio = float(self.get_parameter('desired_bbox_height_ratio').value)
        self.max_v = float(self.get_parameter('max_linear_velocity').value)
        self.max_w = float(self.get_parameter('max_angular_velocity').value)
        self.kp_distance = float(self.get_parameter('kp_distance').value)
        self.kp_heading = float(self.get_parameter('kp_heading').value)
        self.v_slew = float(self.get_parameter('velocity_slew_rate').value)
        self.w_slew = float(self.get_parameter('angular_slew_rate').value)
        self.deadband = float(self.get_parameter('image_center_deadband_px').value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.err_pub = self.create_publisher(Float32, '/perf/target_tracking_error_px', 10)
        self.sub = self.create_subscription(String, '/tracking/target_state', self.target_cb, 10)
        self.current_v = 0.0
        self.current_w = 0.0

    def target_cb(self, msg: String):
        state = TargetState.from_json(msg.data)
        cmd = Twist()
        if state.visible:
            distance_error = self.desired_ratio - state.bbox_height_ratio
            heading_error = 0.0 if abs(state.horizontal_error_px) < self.deadband else state.horizontal_error_px
            target_v = clamp(self.kp_distance * distance_error, -0.15, self.max_v)
            target_w = clamp(-self.kp_heading * heading_error, -self.max_w, self.max_w)
            if state.confidence < 0.35:
                target_v *= 0.4
                target_w *= 0.6
        else:
            target_v = 0.0
            target_w = 0.0

        self.current_v = slew(self.current_v, target_v, self.v_slew)
        self.current_w = slew(self.current_w, target_w, self.w_slew)
        cmd.linear.x = float(self.current_v)
        cmd.angular.z = float(self.current_w)
        self.cmd_pub.publish(cmd)

        err = Float32()
        err.data = abs(float(state.horizontal_error_px)) if state.visible else -1.0
        self.err_pub.publish(err)


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
