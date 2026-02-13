#!/usr/bin/env python3
"""Collect auto-labeled point samples for wave-vs-obstacle classification.

Labeling uses known obstacle positions from sydney_regatta_obstacles.sdf and the
known locked WAM-V spawn pose in VRX competition launch.
"""

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Float32MultiArray


DEFAULT_OBSTACLES = [
    {"name": "mass_obs_buoy_1", "x": -460.0, "y": 240.0, "radius": 8.0},
    {"name": "mass_obs_buoy_2", "x": -640.0, "y": 210.0, "radius": 8.0},
    {"name": "mass_obs_buoy_3", "x": -470.0, "y": 55.0, "radius": 8.0},
    {"name": "mass_obs_buoy_4", "x": -690.0, "y": 95.0, "radius": 8.0},
    {"name": "mass_obs_boat_1", "x": -410.0, "y": 145.0, "radius": 12.0},
    {"name": "mass_obs_boat_2", "x": -585.0, "y": 28.0, "radius": 12.0},
    {"name": "mass_obs_boat_3", "x": -705.0, "y": 185.0, "radius": 12.0},
    {"name": "mass_obs_dock_1", "x": -520.0, "y": 330.0, "radius": 24.0},
    {"name": "mass_obs_dock_2", "x": -680.0, "y": 270.0, "radius": 24.0},
]


class ObstacleDatasetCollector(Node):
    def __init__(self, args):
        super().__init__('obstacle_dataset_collector')
        self.args = args
        self.rng = np.random.default_rng(args.seed)

        self.sensor_yaw_offset = args.sensor_yaw_offset
        self.total_yaw = args.wamv_yaw + self.sensor_yaw_offset
        self._c_yaw = math.cos(self.total_yaw)
        self._s_yaw = math.sin(self.total_yaw)
        self.obstacles = DEFAULT_OBSTACLES
        self.dynamic_obs_world = []
        self._calib_done = False

        self.frame_count = 0
        self.saved_samples = 0
        self.saved_pos = 0
        self.saved_neg = 0

        self.features = []
        self.labels = []
        self.frame_ids = []

        self.create_subscription(
            PointCloud2,
            args.topic,
            self.cloud_callback,
            qos_profile_sensor_data,
        )
        self.dynamic_sub = None
        if args.dynamic_truth_topic:
            self.dynamic_sub = self.create_subscription(
                Float32MultiArray,
                args.dynamic_truth_topic,
                self.dynamic_truth_callback,
                10,
            )

        self.create_timer(1.0, self.report)
        self.get_logger().info(
            f"Collecting from {args.topic}, duration={args.duration:.1f}s, "
            f"range=[{args.range_min:.1f},{args.range_max:.1f}]m, "
            f"init_offset={self.sensor_yaw_offset:.3f}rad, "
            f"dynamic_truth={args.dynamic_truth_topic}"
        )

    def _to_xyz_array(self, msg: PointCloud2) -> np.ndarray:
        raw = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if isinstance(raw, np.ndarray):
            if raw.dtype.fields is not None:
                xyz = np.stack((raw['x'], raw['y'], raw['z']), axis=1)
            else:
                xyz = raw
            return xyz.astype(np.float32, copy=False)
        return np.asarray(list(raw), dtype=np.float32)

    def _obstacle_hit_mask(self, wx: np.ndarray, wy: np.ndarray, radius_pad: float = 0.0) -> np.ndarray:
        hit = np.zeros_like(wx, dtype=bool)
        for obs in self.obstacles:
            r = obs['radius'] + radius_pad
            dx = wx - obs['x']
            dy = wy - obs['y']
            hit |= (dx * dx + dy * dy) <= (r * r)
        for ox, oy, rr in self.dynamic_obs_world:
            r = rr + radius_pad
            dx = wx - ox
            dy = wy - oy
            hit |= (dx * dx + dy * dy) <= (r * r)
        return hit

    def dynamic_truth_callback(self, msg: Float32MultiArray):
        arr = np.asarray(msg.data, dtype=np.float32)
        if arr.size < 3:
            self.dynamic_obs_world = []
            return
        n = arr.size // 3
        arr = arr[: n * 3].reshape(n, 3)
        self.dynamic_obs_world = [(float(x), float(y), float(r)) for x, y, r in arr]

    def _auto_calibrate_offset(self, x: np.ndarray, y: np.ndarray, z: np.ndarray):
        if not self.args.auto_calibrate_offset or self.frame_count > self.args.calib_max_frames:
            return

        radial = np.hypot(x, y)
        mask = (
            (radial >= self.args.range_min)
            & (radial <= self.args.range_max)
            & (z >= self.args.calib_z_min)
        )
        idx = np.flatnonzero(mask)
        if idx.size < 300:
            return

        if idx.size > self.args.calib_max_points:
            idx = self.rng.choice(idx, size=self.args.calib_max_points, replace=False)

        xs = x[idx]
        ys = y[idx]

        best_score = -1
        best_offset = self.sensor_yaw_offset

        for offset_deg in range(-180, 181, self.args.calib_step_deg):
            offset = math.radians(float(offset_deg))
            total_yaw = self.args.wamv_yaw + offset
            c = math.cos(total_yaw)
            s = math.sin(total_yaw)
            wx = c * xs - s * ys + self.args.wamv_x
            wy = s * xs + c * ys + self.args.wamv_y
            hit = self._obstacle_hit_mask(wx, wy, radius_pad=self.args.calib_radius_pad)
            score = int(np.count_nonzero(hit))
            if score > best_score:
                best_score = score
                best_offset = offset

        if best_score >= self.args.calib_min_hits:
            prev = self.sensor_yaw_offset
            self.sensor_yaw_offset = best_offset
            self.total_yaw = self.args.wamv_yaw + self.sensor_yaw_offset
            self._c_yaw = math.cos(self.total_yaw)
            self._s_yaw = math.sin(self.total_yaw)
            self._calib_done = True
            if abs(prev - self.sensor_yaw_offset) > 1e-4:
                self.get_logger().info(
                    f"Auto-calibrated sensor offset: {prev:.3f} -> {self.sensor_yaw_offset:.3f} rad "
                    f"(hits={best_score})"
                )

    def _label_points(self, x: np.ndarray, y: np.ndarray, z: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        # Transform lidar-frame XY points into world XY using known locked WAM-V pose.
        wx = self._c_yaw * x - self._s_yaw * y + self.args.wamv_x
        wy = self._s_yaw * x + self._c_yaw * y + self.args.wamv_y

        obstacle_mask = self._obstacle_hit_mask(wx, wy, radius_pad=0.0)

        radial = np.hypot(x, y)
        in_range = (radial >= self.args.range_min) & (radial <= self.args.range_max)

        pos_mask = in_range & obstacle_mask & (z >= self.args.pos_z_min)
        neg_mask = in_range & (~obstacle_mask) & (z >= self.args.neg_z_min) & (z <= self.args.neg_z_max)
        return pos_mask, neg_mask

    def cloud_callback(self, msg: PointCloud2):
        xyz = self._to_xyz_array(msg)
        if xyz.size == 0:
            return

        finite = np.isfinite(xyz).all(axis=1)
        xyz = xyz[finite]
        if xyz.size == 0:
            return

        self.frame_count += 1

        x = xyz[:, 0]
        y = xyz[:, 1]
        z = xyz[:, 2]
        radial = np.hypot(x, y)

        self._auto_calibrate_offset(x, y, z)
        pos_mask, neg_mask = self._label_points(x, y, z)

        pos_idx = np.flatnonzero(pos_mask)
        neg_idx = np.flatnonzero(neg_mask)

        if pos_idx.size == 0 or neg_idx.size == 0:
            return

        n_pos = min(pos_idx.size, self.args.max_pos_per_frame)
        n_neg = min(neg_idx.size, self.args.max_neg_per_frame)

        pos_sel = self.rng.choice(pos_idx, size=n_pos, replace=(pos_idx.size < n_pos))
        neg_sel = self.rng.choice(neg_idx, size=n_neg, replace=(neg_idx.size < n_neg))

        idx = np.concatenate([pos_sel, neg_sel])
        lbl = np.concatenate([
            np.ones(n_pos, dtype=np.int64),
            np.zeros(n_neg, dtype=np.int64),
        ])

        feats = np.column_stack([
            x[idx],
            y[idx],
            z[idx],
            radial[idx],
            np.abs(z[idx]),
            np.arctan2(y[idx], x[idx]),
        ]).astype(np.float32)

        self.features.append(feats)
        self.labels.append(lbl)
        self.frame_ids.append(np.full(idx.shape[0], self.frame_count, dtype=np.int32))

        self.saved_samples += idx.shape[0]
        self.saved_pos += n_pos
        self.saved_neg += n_neg

    def report(self):
        self.get_logger().info(
            f"frames={self.frame_count:4d}, samples={self.saved_samples:7d}, "
            f"pos={self.saved_pos:6d}, neg={self.saved_neg:6d}, "
            f"offset={self.sensor_yaw_offset:.3f}"
        )

    def save(self):
        if not self.features:
            raise RuntimeError('No samples collected. Check topics/world settings.')

        x = np.concatenate(self.features, axis=0)
        y = np.concatenate(self.labels, axis=0)
        fid = np.concatenate(self.frame_ids, axis=0)

        out_path = Path(self.args.output).expanduser()
        out_path.parent.mkdir(parents=True, exist_ok=True)

        meta = {
            'topic': self.args.topic,
            'duration': self.args.duration,
            'range_min': self.args.range_min,
            'range_max': self.args.range_max,
            'wamv_x': self.args.wamv_x,
            'wamv_y': self.args.wamv_y,
            'wamv_yaw': self.args.wamv_yaw,
            'sensor_yaw_offset': self.args.sensor_yaw_offset,
            'sensor_yaw_offset_final': self.sensor_yaw_offset,
            'total_yaw': self.total_yaw,
            'auto_calibrated': self._calib_done,
            'seed': self.args.seed,
            'obstacles': self.obstacles,
            'dynamic_truth_topic': self.args.dynamic_truth_topic,
        }

        np.savez_compressed(
            out_path,
            features=x,
            labels=y,
            frame_ids=fid,
            feature_names=np.array(['x', 'y', 'z', 'radial', 'abs_z', 'bearing']),
            meta_json=np.array(json.dumps(meta), dtype=object),
        )

        self.get_logger().info(
            f"Saved dataset: {out_path} | samples={x.shape[0]} pos={int(y.sum())} neg={int((y==0).sum())}"
        )


def parse_args():
    p = argparse.ArgumentParser(description='Collect auto-labeled obstacle dataset from VRX lidar')
    p.add_argument('--topic', default='/wamv/sensors/lidars/lidar_wamv_sensor/points')
    p.add_argument('--dynamic-truth-topic', default='')
    p.add_argument('--output', default='~/vrx_ws/src/mass_perception/data/obstacle_dataset.npz')
    p.add_argument('--duration', type=float, default=90.0)
    p.add_argument('--range-min', type=float, default=20.0)
    p.add_argument('--range-max', type=float, default=220.0)
    p.add_argument('--pos-z-min', type=float, default=0.0)
    p.add_argument('--neg-z-min', type=float, default=-0.8)
    p.add_argument('--neg-z-max', type=float, default=1.6)
    p.add_argument('--max-pos-per-frame', type=int, default=700)
    p.add_argument('--max-neg-per-frame', type=int, default=700)
    p.add_argument('--wamv-x', type=float, default=-532.0)
    p.add_argument('--wamv-y', type=float, default=162.0)
    p.add_argument('--wamv-yaw', type=float, default=1.0)
    p.add_argument('--sensor-yaw-offset', type=float, default=math.pi)
    p.add_argument('--auto-calibrate-offset', action='store_true', default=True)
    p.add_argument('--calib-step-deg', type=int, default=3)
    p.add_argument('--calib-z-min', type=float, default=1.3)
    p.add_argument('--calib-radius-pad', type=float, default=8.0)
    p.add_argument('--calib-min-hits', type=int, default=150)
    p.add_argument('--calib-max-frames', type=int, default=30)
    p.add_argument('--calib-max-points', type=int, default=5000)
    p.add_argument('--seed', type=int, default=42)
    return p.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = ObstacleDatasetCollector(args)

    end = time.time() + args.duration
    try:
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        try:
            node.save()
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
