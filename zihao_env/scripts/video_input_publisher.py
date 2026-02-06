#!/usr/bin/env python3
"""
Publish video or camera frames to a ROS2 image topic.
Used for real video testing later.
"""

import os
import time
import argparse

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

try:
    import cv2
except Exception:
    cv2 = None

try:
    from cv_bridge import CvBridge
except Exception:
    CvBridge = None


class VideoPublisher(Node):
    def __init__(self, source, topic, fps, loop, frame_id):
        super().__init__("mass_video_publisher")
        self.source = source
        self.topic = topic
        self.fps = fps
        self.loop = loop
        self.frame_id = frame_id
        self.bridge = CvBridge() if CvBridge is not None else None

        self.pub = self.create_publisher(Image, self.topic, 10)
        self.timer = self.create_timer(1.0 / fps if fps > 0 else 0.1, self.tick)

        self.cap = cv2.VideoCapture(source) if cv2 is not None else None
        if self.cap is None or not self.cap.isOpened():
            self.get_logger().error("Failed to open video source")

    def tick(self):
        if self.cap is None or not self.cap.isOpened():
            return
        ret, frame = self.cap.read()
        if not ret:
            if self.loop:
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                return
            self.get_logger().info("Video ended")
            rclpy.shutdown()
            return

        if self.bridge is None:
            return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)


def parse_source(value: str):
    if value.isdigit():
        return int(value)
    return value


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--video", required=True, help="Video file path or camera index")
    parser.add_argument("--topic", default="/mass/real_video/image_raw")
    parser.add_argument("--fps", type=float, default=15.0)
    parser.add_argument("--loop", action="store_true")
    parser.add_argument("--frame-id", default="camera")
    args = parser.parse_args()

    source = parse_source(args.video)

    if cv2 is None or CvBridge is None:
        print("opencv-python or cv_bridge not available")
        return

    rclpy.init()
    node = VideoPublisher(source, args.topic, args.fps, args.loop, args.frame_id)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
