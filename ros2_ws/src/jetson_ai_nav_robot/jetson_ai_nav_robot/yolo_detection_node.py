import json
import os
import time
from pathlib import Path
from typing import List, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float32

from .messages import Detection

COCO_NAMES = [
    'person','bicycle','car','motorcycle','airplane','bus','train','truck','boat','traffic light',
    'fire hydrant','stop sign','parking meter','bench','bird','cat','dog','horse','sheep','cow',
    'elephant','bear','zebra','giraffe','backpack','umbrella','handbag','tie','suitcase','frisbee',
    'skis','snowboard','sports ball','kite','baseball bat','baseball glove','skateboard','surfboard',
    'tennis racket','bottle','wine glass','cup','fork','knife','spoon','bowl','banana','apple',
    'sandwich','orange','broccoli','carrot','hot dog','pizza','donut','cake','chair','couch',
    'potted plant','bed','dining table','toilet','tv','laptop','mouse','remote','keyboard','cell phone',
    'microwave','oven','toaster','sink','refrigerator','book','clock','vase','scissors','teddy bear',
    'hair drier','toothbrush'
]


class YoloDetectionNode(Node):
    def __init__(self):
        super().__init__('yolo_detection_node')
        self.declare_parameter('model_path', 'models/yolov8n.onnx')
        self.declare_parameter('class_names_path', '')
        self.declare_parameter('confidence_threshold', 0.45)
        self.declare_parameter('nms_threshold', 0.45)
        self.declare_parameter('target_class', 'person')

        self.model_path = str(self.get_parameter('model_path').value)
        self.conf_th = float(self.get_parameter('confidence_threshold').value)
        self.nms_th = float(self.get_parameter('nms_threshold').value)
        self.target_class = str(self.get_parameter('target_class').value)
        self.class_names = self.load_class_names(str(self.get_parameter('class_names_path').value))

        self.bridge = CvBridge()
        self.net = self.load_model(self.model_path)

        self.sub = self.create_subscription(Image, '/camera/image_raw', self.image_cb, 5)
        self.det_pub = self.create_publisher(String, '/vision/detections', 10)
        self.fps_pub = self.create_publisher(Float32, '/perf/perception_fps', 10)
        self.vis_pub = self.create_publisher(Image, '/vision/debug_image', 5)

        self.last_t = time.perf_counter()
        self.get_logger().info(f'YOLO detection node running: model={self.model_path}, target={self.target_class}')

    def load_class_names(self, path: str) -> List[str]:
        if path and Path(path).exists():
            return [x.strip() for x in Path(path).read_text().splitlines() if x.strip()]
        return COCO_NAMES

    def load_model(self, path: str):
        if not Path(path).exists():
            self.get_logger().warning(f'Model not found at {path}. Node will run HSV/contour fallback detector.')
            return None
        net = cv2.dnn.readNet(path)
        try:
            net.setPreferableBackend(cv2.dnn.DNN_BACKEND_CUDA)
            net.setPreferableTarget(cv2.dnn.DNN_TARGET_CUDA_FP16)
        except Exception:
            net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
            net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        return net

    def image_cb(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        t0 = time.perf_counter()
        if self.net is not None:
            detections = self.detect_yolo(frame, msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
        else:
            detections = self.detect_fallback(frame, msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)

        payload = [d.__dict__ for d in detections]
        out = String()
        out.data = json.dumps(payload, separators=(',', ':'))
        self.det_pub.publish(out)

        fps = 1.0 / max(1e-6, time.perf_counter() - t0)
        fps_msg = Float32()
        fps_msg.data = float(fps)
        self.fps_pub.publish(fps_msg)

        

        debug = self.draw_debug(frame, detections)
        dbg_msg = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
        dbg_msg.header = msg.header
        self.vis_pub.publish(dbg_msg)

    def detect_yolo(self, frame: np.ndarray, stamp_ns: int) -> List[Detection]:
        image_h, image_w = frame.shape[:2]
        inp_w = inp_h = 640
        blob = cv2.dnn.blobFromImage(frame, 1/255.0, (inp_w, inp_h), swapRB=True, crop=False)
        self.net.setInput(blob)
        outputs = self.net.forward()
        predictions = np.squeeze(outputs)
        if predictions.ndim == 1:
            predictions = np.expand_dims(predictions, 0)
        if predictions.shape[0] < predictions.shape[1] and predictions.shape[0] in (84, 85):
            predictions = predictions.T

        boxes: List[Tuple[int, int, int, int]] = []
        scores: List[float] = []
        class_ids: List[int] = []

        x_scale = image_w / inp_w
        y_scale = image_h / inp_h

        for row in predictions:
            if len(row) < 6:


                continue
            cx, cy, w, h = row[:4]
            cls_scores = row[4:]
            class_id = int(np.argmax(cls_scores))
            confidence = float(cls_scores[class_id])
            if confidence < self.conf_th:
                continue
            x = int((cx - w / 2) * x_scale)
            y = int((cy - h / 2) * y_scale)
            bw = int(w * x_scale)
            bh = int(h * y_scale)
            boxes.append((x, y, bw, bh))
            scores.append(confidence)
            class_ids.append(class_id)



        keep = cv2.dnn.NMSBoxes(boxes, scores, self.conf_th, self.nms_th)
        result: List[Detection] = []
        for idx in np.array(keep).flatten().tolist() if len(keep) else []:
            label = self.class_names[class_ids[idx]] if class_ids[idx] < len(self.class_names) else str(class_ids[idx])
            x, y, w, h = boxes[idx]
            result.append(Detection(label, scores[idx], x, y, w, h, image_w, image_h, stamp_ns))
        return result
    

    def detect_fallback(self, frame: np.ndarray, stamp_ns: int) -> List[Detection]:
        image_h, image_w = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower = np.array([35, 70, 70])
        upper = np.array([90, 255, 255])

        mask = cv2.inRange(hsv, lower, upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        detections: List[Detection] = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < 600:
                continue
            x, y, w, h = cv2.boundingRect(c)
            detections.append(Detection('target', min(0.99, area / (image_w * image_h)), x, y, w, h, image_w, image_h, stamp_ns))
        return sorted(detections, key=lambda d: d.confidence, reverse=True)[:5]

    def draw_debug(self, frame: np.ndarray, detections: List[Detection]) -> np.ndarray:
        img = frame.copy()
        for d in detections:
            cv2.rectangle(img, (d.x, d.y), (d.x + d.w, d.y + d.h), (0, 255, 0), 2)
            cv2.putText(img, f'{d.label}:{d.confidence:.2f}', (d.x, max(20, d.y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
        cv2.line(img, (img.shape[1] // 2, 0), (img.shape[1] // 2, img.shape[0]), (255, 0, 0), 1)
        return img


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
