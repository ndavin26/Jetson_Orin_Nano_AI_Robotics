import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32, String

try:
    import serial
except Exception:
    serial = None

from .utils import diff_drive_wheel_speeds, safe_float, safe_int


class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('serial_baud', 115200)
        self.declare_parameter('wheel_base_m', 0.185)
        self.declare_parameter('wheel_radius_m', 0.0325)
        self.declare_parameter('command_rate_hz', 30)

        self.port = str(self.get_parameter('serial_port').value)
        self.baud = int(self.get_parameter('serial_baud').value)
        self.wheel_base = float(self.get_parameter('wheel_base_m').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius_m').value)
        self.rate = int(self.get_parameter('command_rate_hz').value)

        self.ser: Optional[object] = None
        self.cmd = Twist()
        self.last_cmd_t = time.monotonic()
        self.odom_pub = self.create_publisher(Odometry, '/wheel/odom_raw', 10)
        self.status_pub = self.create_publisher(String, '/motor/status', 10)
        self.latency_pub = self.create_publisher(Float32, '/perf/control_latency_ms', 10)
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.timer = self.create_timer(1.0 / max(1, self.rate), self.io_cycle)
        self.open_serial()

    def open_serial(self):
        if serial is None:
            self.get_logger().error('pyserial not available')
            return
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.005)
            time.sleep(1.5)
            self.get_logger().info(f'Connected to ESP32 motor controller on {self.port}@{self.baud}')
        except Exception as exc:
            self.get_logger().warning(f'Cannot open serial port {self.port}: {exc}')
            self.ser = None

    def cmd_cb(self, msg: Twist):
        self.cmd = msg
        self.last_cmd_t = time.monotonic()

    def io_cycle(self):
        now = time.monotonic()
        v = self.cmd.linear.x if now - self.last_cmd_t < 0.50 else 0.0
        w = self.cmd.angular.z if now - self.last_cmd_t < 0.50 else 0.0
        left_rad_s, right_rad_s = diff_drive_wheel_speeds(v, w, self.wheel_base, self.wheel_radius)
        line = f'CMD,{left_rad_s:.4f},{right_rad_s:.4f},{int(time.time_ns()//1000000)}\n'

        if self.ser is None:
            return
        try:
            self.ser.write(line.encode('ascii'))
            for _ in range(4):
                raw = self.ser.readline().decode('ascii', errors='ignore').strip()
                if raw:
                    self.parse_telemetry(raw)
        except Exception as exc:
            self.get_logger().warning(f'Serial I/O failed: {exc}')
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def parse_telemetry(self, line: str):
        if not line.startswith('TEL,'):
            msg = String()
            msg.data = line
            self.status_pub.publish(msg)
            return
        parts = line.split(',')
        if len(parts) < 8:
            return
        left_ticks = safe_int(parts[1])
        right_ticks = safe_int(parts[2])
        left_rpm = safe_float(parts[3])
        right_rpm = safe_float(parts[4])
        yaw_rate = safe_float(parts[5])
        battery_mv = safe_int(parts[6])
        esp_stamp_ms = safe_int(parts[7])

        status = String()
        status.data = line
        self.status_pub.publish(status)

        latency = Float32()
        latency.data = float((int(time.time_ns() // 1000000) - esp_stamp_ms) if esp_stamp_ms else 0)
        self.latency_pub.publish(latency)

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.twist.twist.linear.x = ((left_rpm + right_rpm) * 0.5) * 2.0 * 3.1415926535 / 60.0 * self.wheel_radius
        odom.twist.twist.angular.z = yaw_rate * 3.1415926535 / 180.0
        self.odom_pub.publish(odom)

    def destroy_node(self):
        if self.ser is not None:
            try:
                self.ser.write(b'CMD,0,0,0\n')
                self.ser.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
