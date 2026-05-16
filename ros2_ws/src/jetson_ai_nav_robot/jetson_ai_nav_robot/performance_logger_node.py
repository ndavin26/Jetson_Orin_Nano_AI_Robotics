import csv
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String


class PerformanceLoggerNode(Node):
    def __init__(self):
        super().__init__('performance_logger_node')
        self.declare_parameter('log_path', 'robot_runtime_log.csv')
        self.path = Path(str(self.get_parameter('log_path').value))
        self.values = {
            'perception_fps': 0.0,
            'tracking_error_px': -1.0,
            'control_latency_ms': 0.0,
            'motor_status': '',
        }
        self.file = self.path.open('w', newline='')
        self.writer = csv.DictWriter(self.file, fieldnames=['time_sec'] + list(self.values.keys()))
        self.writer.writeheader()
        self.create_subscription(Float32, '/perf/perception_fps', self.fps_cb, 10)
        self.create_subscription(Float32, '/perf/target_tracking_error_px', self.err_cb, 10)
        self.create_subscription(Float32, '/perf/control_latency_ms', self.lat_cb, 10)
        self.create_subscription(String, '/motor/status', self.motor_cb, 10)
        self.timer = self.create_timer(0.5, self.write_row)

    def fps_cb(self, msg): self.values['perception_fps'] = float(msg.data)
    def err_cb(self, msg): self.values['tracking_error_px'] = float(msg.data)
    def lat_cb(self, msg): self.values['control_latency_ms'] = float(msg.data)
    def motor_cb(self, msg): self.values['motor_status'] = msg.data[:160]

    def write_row(self):
        row = {'time_sec': f'{time.time():.3f}', **self.values}
        self.writer.writerow(row)
        self.file.flush()

    def destroy_node(self):
        try:
            self.file.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PerformanceLoggerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
