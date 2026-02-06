#!/usr/bin/env python3
"""
MASS Deep Learning Perception Node (placeholder)
- Subscribes to image topic
- Runs optional ONNX inference
- Publishes JSON detections + optional annotated image
"""

import os
import time
import json
import threading
from typing import List, Dict, Any

import yaml
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image

try:
    import cv2
except Exception:
    cv2 = None

try:
    from cv_bridge import CvBridge
except Exception:
    CvBridge = None


class BaseDetector:
    def infer(self, image: np.ndarray) -> List[Dict[str, Any]]:
        return []


class DummyDetector(BaseDetector):
    def infer(self, image: np.ndarray) -> List[Dict[str, Any]]:
        return []


class OnnxDetector(BaseDetector):
    def __init__(self, model_path: str, input_size, conf_thresh: float, class_names: List[str]):
        try:
            import onnxruntime as ort
        except Exception as e:
            raise RuntimeError(f"onnxruntime not available: {e}")

        self.model_path = model_path
        self.conf_thresh = conf_thresh
        self.class_names = class_names
        self.input_w = int(input_size[0])
        self.input_h = int(input_size[1])

        providers = ["CPUExecutionProvider"]
        self.session = ort.InferenceSession(model_path, providers=providers)
        self.input_name = self.session.get_inputs()[0].name

    def _preprocess(self, image: np.ndarray):
        h, w = image.shape[:2]
        resized = cv2.resize(image, (self.input_w, self.input_h))
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
        tensor = rgb.astype(np.float32) / 255.0
        tensor = np.transpose(tensor, (2, 0, 1))[None, ...]
        return tensor, (w, h)

    def infer(self, image: np.ndarray) -> List[Dict[str, Any]]:
        if cv2 is None:
            return []
        tensor, (orig_w, orig_h) = self._preprocess(image)
        outputs = self.session.run(None, {self.input_name: tensor})
        if not outputs:
            return []

        data = outputs[0]
        if data.ndim == 3:
            data = data[0]
        if data.ndim != 2 or data.shape[1] < 5:
            return []

        detections = []
        for row in data:
            score = float(row[4])
            if score < self.conf_thresh:
                continue
            x1, y1, x2, y2 = row[0:4]
            cls_id = int(row[5]) if row.shape[0] > 5 else 0
            label = self.class_names[cls_id] if cls_id < len(self.class_names) else str(cls_id)

            # Map to original image size (assumes coordinates in input space)
            sx = orig_w / float(self.input_w)
            sy = orig_h / float(self.input_h)
            det = {
                "bbox": [
                    max(0, x1 * sx),
                    max(0, y1 * sy),
                    max(0, (x2 - x1) * sx),
                    max(0, (y2 - y1) * sy),
                ],
                "score": score,
                "class": label,
            }
            detections.append(det)
        return detections


def load_config(path: str) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    return cfg or {}


class MassDLPerceptionNode(Node):
    def __init__(self, cfg: Dict[str, Any]):
        super().__init__("mass_dl_perception_node")

        self.cfg = cfg
        self.bridge = CvBridge() if CvBridge is not None else None
        self.last_pub = 0.0
        self.lock = threading.Lock()

        topics = cfg.get("topics", {})
        self.input_topic = topics.get("input_image", "/wamv/sensors/cameras/front_left_camera_sensor/image_raw")
        self.output_det = topics.get("output_detections", "/mass/dl/detections")
        self.output_annotated = topics.get("output_annotated", "/mass/dl/annotated_image")

        runtime = cfg.get("runtime", {})
        self.max_fps = float(runtime.get("max_fps", 15))
        self.use_annotation = bool(runtime.get("use_annotation", True))

        self.det_pub = self.create_publisher(String, self.output_det, 10)
        self.ann_pub = self.create_publisher(Image, self.output_annotated, 10)

        self.sub = self.create_subscription(Image, self.input_topic, self.image_cb, 10)

        self.detector = self._build_detector(cfg.get("model", {}))
        self.get_logger().info(f"MASS DL node ready. Input: {self.input_topic}")

    def _build_detector(self, model_cfg: Dict[str, Any]) -> BaseDetector:
        backend = (model_cfg.get("backend") or "dummy").lower()
        if backend == "onnx":
            model_path = os.path.expanduser(model_cfg.get("path", ""))
            if not model_path or not os.path.isfile(model_path):
                self.get_logger().warn("ONNX model not found, fallback to dummy")
                return DummyDetector()
            try:
                return OnnxDetector(
                    model_path,
                    model_cfg.get("input_size", [640, 640]),
                    float(model_cfg.get("confidence", 0.25)),
                    model_cfg.get("class_names", ["target"]),
                )
            except Exception as e:
                self.get_logger().warn(f"ONNX init failed: {e}")
                return DummyDetector()
        return DummyDetector()

    def image_cb(self, msg: Image):
        if self.bridge is None or cv2 is None:
            return

        now = time.time()
        if self.max_fps > 0 and now - self.last_pub < 1.0 / self.max_fps:
            return
        self.last_pub = now

        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return

        detections = self.detector.infer(image)

        # publish detections as JSON
        det_msg = {
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "frame_id": msg.header.frame_id,
            "detections": detections,
        }
        self.det_pub.publish(String(data=json.dumps(det_msg, separators=(",", ":"))))

        if self.use_annotation:
            annotated = image.copy()
            for det in detections:
                x, y, w, h = det["bbox"]
                pt1 = (int(x), int(y))
                pt2 = (int(x + w), int(y + h))
                cv2.rectangle(annotated, pt1, pt2, (0, 255, 0), 2)
                label = f"{det['class']} {det['score']:.2f}"
                cv2.putText(annotated, label, (pt1[0], max(0, pt1[1] - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            try:
                ann_msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
                ann_msg.header = msg.header
                self.ann_pub.publish(ann_msg)
            except Exception:
                pass


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="/home/zihao/vrx_ws/zihao_env/configs/mass_dl_config.yaml")
    args = parser.parse_args()

    cfg = load_config(args.config)
    rclpy.init()
    node = MassDLPerceptionNode(cfg)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
