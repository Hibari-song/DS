#!/usr/bin/env python3
"""Quick LiDAR sanity checker for sparse obstacle fields in VRX.

Subscribes to PointCloud2 and reports stable high-z obstacle cells in lidar frame.
"""

import argparse
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2


class LidarObstacleQuickcheck(Node):
    def __init__(self, args):
        super().__init__('lidar_obstacle_quickcheck')
        self.args = args

        self.frames_total = 0
        self.points_total = 0
        self.points_roi_total = 0
        self.cells = {}  # (gx, gy) -> [frames_seen, total_points]
        self.last_report_time = time.time()

        self.sub = self.create_subscription(
            PointCloud2,
            args.topic,
            self.on_cloud,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f"Listening on {args.topic}, duration={args.duration:.1f}s, "
            f"z>{args.z_threshold:.2f}m, range=[{args.range_min:.1f},{args.range_max:.1f}]m"
        )

    def on_cloud(self, msg: PointCloud2):
        raw = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if isinstance(raw, np.ndarray):
            # Humble may return a structured ndarray directly.
            if raw.dtype.fields is not None:
                pts = np.stack((raw['x'], raw['y'], raw['z']), axis=1).astype(np.float32, copy=False)
            else:
                pts = np.asarray(raw, dtype=np.float32)
        else:
            pts = np.asarray(list(raw), dtype=np.float32)

        if pts.size == 0:
            return

        x = pts[:, 0]
        y = pts[:, 1]
        z = pts[:, 2]
        r = np.hypot(x, y)

        roi_mask = (
            (r >= self.args.range_min)
            & (r <= self.args.range_max)
            & (z > self.args.z_threshold)
        )

        roi_pts = pts[roi_mask]

        self.frames_total += 1
        self.points_total += pts.shape[0]
        self.points_roi_total += roi_pts.shape[0]

        if roi_pts.shape[0] > 0:
            gx = np.floor(roi_pts[:, 0] / self.args.cell_size).astype(np.int32)
            gy = np.floor(roi_pts[:, 1] / self.args.cell_size).astype(np.int32)

            cell_pairs = np.stack((gx, gy), axis=1)
            unique_cells, counts = np.unique(cell_pairs, axis=0, return_counts=True)

            keep = counts >= self.args.min_cell_points
            for cell, count in zip(unique_cells[keep], counts[keep]):
                key = (int(cell[0]), int(cell[1]))
                stat = self.cells.setdefault(key, [0, 0])
                stat[0] += 1
                stat[1] += int(count)

        now = time.time()
        if now - self.last_report_time >= 1.0:
            avg_pts = self.points_total / max(1, self.frames_total)
            avg_roi = self.points_roi_total / max(1, self.frames_total)
            self.get_logger().info(
                f"frames={self.frames_total:4d}, avg_pts/frame={avg_pts:7.1f}, "
                f"avg_roi_pts/frame={avg_roi:7.1f}, tracked_cells={len(self.cells):4d}"
            )
            self.last_report_time = now

    def summarize(self):
        stable_min_frames = max(3, int(math.ceil(self.frames_total * self.args.stable_ratio)))
        stable = []
        for (gx, gy), (frames_seen, total_count) in self.cells.items():
            if frames_seen < stable_min_frames:
                continue
            cx = (gx + 0.5) * self.args.cell_size
            cy = (gy + 0.5) * self.args.cell_size
            cr = math.hypot(cx, cy)
            bearing = math.degrees(math.atan2(cy, cx))
            stable.append(
                {
                    'gx': gx,
                    'gy': gy,
                    'frames_seen': frames_seen,
                    'avg_count': total_count / frames_seen,
                    'range': cr,
                    'bearing_deg': bearing,
                    'x': cx,
                    'y': cy,
                }
            )

        stable.sort(key=lambda item: (item['frames_seen'], item['avg_count']), reverse=True)

        self.get_logger().info('================ Quickcheck Summary ================')
        self.get_logger().info(
            f"frames={self.frames_total}, avg_pts/frame={self.points_total / max(1, self.frames_total):.1f}, "
            f"avg_roi_pts/frame={self.points_roi_total / max(1, self.frames_total):.1f}"
        )
        self.get_logger().info(
            f"stable cells (seen in >= {stable_min_frames} frames): {len(stable)}"
        )

        top_k = min(self.args.top_k, len(stable))
        for i in range(top_k):
            c = stable[i]
            self.get_logger().info(
                f"[{i+1:02d}] range={c['range']:6.1f}m, bearing={c['bearing_deg']:7.1f}deg, "
                f"xy=({c['x']:7.1f},{c['y']:7.1f}), seen={c['frames_seen']:3d}, "
                f"avg_cell_pts={c['avg_count']:5.1f}"
            )


def parse_args():
    parser = argparse.ArgumentParser(description='Quick LiDAR obstacle visibility checker')
    parser.add_argument('--topic', default='/wamv/sensors/lidars/lidar_wamv_sensor/points')
    parser.add_argument('--duration', type=float, default=20.0)
    parser.add_argument('--z-threshold', type=float, default=1.5)
    parser.add_argument('--range-min', type=float, default=50.0)
    parser.add_argument('--range-max', type=float, default=220.0)
    parser.add_argument('--cell-size', type=float, default=4.0)
    parser.add_argument('--min-cell-points', type=int, default=8)
    parser.add_argument('--stable-ratio', type=float, default=0.30)
    parser.add_argument('--top-k', type=int, default=12)
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = LidarObstacleQuickcheck(args)

    end_time = time.time() + args.duration
    try:
        while rclpy.ok() and time.time() < end_time:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.summarize()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
