import json
import time
from typing import List


import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .messages import Detection, TargetState


class TargetTrackingNode(Node):
    def __init__(self):
        super().__init__('target_tracking_node')
        self.declare_parameter('target_class', 'person')
        self.declare_parameter('target_timeout_sec', 0.60)

        self.target_class = str(self.get_parameter('target_class').value)
        self.timeout = float(self.get_parameter('target_timeout_sec').value)
        self.target_pub = self.create_publisher(String, '/tracking/target_state', 10)
        self.sub = self.create_subscription(String, '/vision/detections', self.detection_cb, 10)
        self.last_target = None
        self.last_seen = 0.0
        self.timer = self.create_timer(0.05, self.publish_timeout_state)

    def detection_cb(self, msg: String):
        raw = json.loads(msg.data) if msg.data else []
        detections: List[Detection] = [Detection(**d) for d in raw]
        candidates = [d for d in detections if d.label == self.target_class]
        if not candidates and self.target_class == 'person':
            candidates = [d for d in detections if d.label in ('target', 'person')]
        if not candidates:
            return
        best = max(candidates, key=lambda d: d.confidence * max(1, d.w * d.h))
        cx = best.x + best.w * 0.5
        horizontal_error_px = cx - best.image_w * 0.5
        bbox_height_ratio = best.h / max(1.0, float(best.image_h))
        state = TargetState(
            visible=True,
            horizontal_error_px=float(horizontal_error_px),
            bbox_height_ratio=float(bbox_height_ratio),
            confidence=float(best.confidence),
            age_sec=0.0,
            stamp_ns=best.stamp_ns,
        )
        self.last_target = state
        self.last_seen = time.monotonic()
        self.publish_state(state)

    def publish_timeout_state(self):
        age = time.monotonic() - self.last_seen
        if self.last_target is None or age <= self.timeout:
            return
        state = TargetState(False, 0.0, 0.0, 0.0, float(age), time.monotonic_ns())
        self.publish_state(state)

    def publish_state(self, state: TargetState):
        msg = String()
        msg.data = state.to_json()
        self.target_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TargetTrackingNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
