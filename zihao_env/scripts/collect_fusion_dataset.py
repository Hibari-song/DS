#!/usr/bin/env python3
import argparse
import os
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid


class FusionDatasetCollector(Node):
    def __init__(self, topic, max_frames, stride, out_path, save_every):
        super().__init__("fusion_dataset_collector")
        self.topic = topic
        self.max_frames = max_frames
        self.stride = stride
        self.out_path = out_path
        self.save_every = max(1, save_every)
        self.frames = []
        self._count = 0
        self.meta = {}
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.sub = self.create_subscription(OccupancyGrid, topic, self._cb, qos)
        self.timer = self.create_timer(5.0, self._report)

    def _report(self):
        self.get_logger().info(f"frames collected: {len(self.frames)}")

    def _save(self):
        frames = np.asarray(self.frames, dtype=np.int16)
        os.makedirs(os.path.dirname(self.out_path), exist_ok=True)
        np.savez(self.out_path, frames=frames, meta=self.meta)
        self.get_logger().info(f"saved dataset: {self.out_path} frames={frames.shape}")

    def _cb(self, msg: OccupancyGrid):
        self._count += 1
        if self._count % self.stride != 0:
            return

        data = np.array(msg.data, dtype=np.int16)
        h = int(msg.info.height)
        w = int(msg.info.width)
        if h <= 0 or w <= 0:
            return

        if data.size != h * w:
            return

        grid = data.reshape((h, w))
        self.frames.append(grid)
        self.meta = {
            "resolution": msg.info.resolution,
            "frame_id": msg.header.frame_id,
            "origin_x": msg.info.origin.position.x,
            "origin_y": msg.info.origin.position.y,
        }
        if len(self.frames) % self.save_every == 0:
            self._save()

        if self.max_frames > 0 and len(self.frames) >= self.max_frames:
            self.get_logger().info("max frames reached")
            self._save()
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description="Collect fusion dataset from OccupancyGrid.")
    parser.add_argument("--topic", default="/mass/risk_grid_map_local",
                        help="Input grid topic")
    parser.add_argument("--out", required=True, help="Output npz path")
    parser.add_argument("--max-frames", type=int, default=2000, help="Max frames")
    parser.add_argument("--stride", type=int, default=1, help="Frame stride")
    parser.add_argument("--save-every", type=int, default=20, help="Autosave every N frames")
    args = parser.parse_args()

    rclpy.init()
    node = FusionDatasetCollector(args.topic, args.max_frames, args.stride, args.out, args.save_every)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    if len(node.frames) > 0:
        node._save()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
