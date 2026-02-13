#!/usr/bin/env python3
"""Realtime obstacle point classification with trained PointNet-Lite."""

import argparse
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
import torch
import torch.nn as nn


class PointNetLite(nn.Module):
    def __init__(self, in_dim: int):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(in_dim, 64),
            nn.ReLU(),
            nn.Linear(64, 128),
            nn.ReLU(),
            nn.Dropout(0.1),
            nn.Linear(128, 64),
            nn.ReLU(),
            nn.Linear(64, 2),
        )

    def forward(self, x):
        return self.net(x)


class ObstacleInferenceNode(Node):
    def __init__(self, args):
        super().__init__('obstacle_inference_node')
        self.args = args

        ckpt = torch.load(args.model, map_location='cpu')
        self.mean = np.asarray(ckpt['feature_mean'], dtype=np.float32)
        self.std = np.asarray(ckpt['feature_std'], dtype=np.float32)
        self.feature_names = [str(x) for x in ckpt.get('feature_names', [])]

        self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        self.model = PointNetLite(in_dim=self.mean.shape[0])
        self.model.load_state_dict(ckpt['model_state'])
        self.model.to(self.device)
        self.model.eval()

        self.pub = self.create_publisher(PointCloud2, args.output_topic, 10)
        self.sub = self.create_subscription(
            PointCloud2,
            args.input_topic,
            self.on_cloud,
            qos_profile_sensor_data,
        )

        self.last_log = time.time()
        self.get_logger().info(
            f"Loaded model={args.model}, device={self.device}, in_dim={self.mean.shape[0]}, "
            f"in={args.input_topic}, out={args.output_topic}"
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

    def _build_features(self, xyz: np.ndarray) -> np.ndarray:
        x = xyz[:, 0]
        y = xyz[:, 1]
        z = xyz[:, 2]
        radial = np.hypot(x, y)
        feats = np.column_stack([
            x,
            y,
            z,
            radial,
            np.abs(z),
            np.arctan2(y, x),
        ]).astype(np.float32)
        return feats

    def on_cloud(self, msg: PointCloud2):
        xyz = self._to_xyz_array(msg)
        if xyz.size == 0:
            return

        finite = np.isfinite(xyz).all(axis=1)
        xyz = xyz[finite]
        if xyz.shape[0] == 0:
            return

        feats = self._build_features(xyz)
        feats = (feats - self.mean) / self.std

        with torch.no_grad():
            x_t = torch.from_numpy(feats).to(self.device)
            logits = self.model(x_t)
            probs = torch.softmax(logits, dim=1)[:, 1]
            pred = probs >= self.args.obstacle_prob_threshold
            pred_np = pred.cpu().numpy()
            prob_np = probs.cpu().numpy()

        obstacle_pts = xyz[pred_np]
        out_msg = pc2.create_cloud_xyz32(msg.header, obstacle_pts.tolist())
        self.pub.publish(out_msg)

        now = time.time()
        if now - self.last_log >= 1.0:
            ratio = float(pred_np.mean()) if pred_np.size else 0.0
            mean_p = float(prob_np.mean()) if prob_np.size else 0.0
            self.get_logger().info(
                f"points={xyz.shape[0]:5d}, obstacle={obstacle_pts.shape[0]:5d}, "
                f"ratio={ratio:.3f}, mean_p={mean_p:.3f}"
            )
            self.last_log = now


def parse_args():
    p = argparse.ArgumentParser(description='Obstacle inference node with PointNet-Lite')
    p.add_argument('--model', default='~/vrx_ws/src/mass_perception/models/pointnet_lite_obstacle.pt')
    p.add_argument('--input-topic', default='/wamv/sensors/lidars/lidar_wamv_sensor/points')
    p.add_argument('--output-topic', default='/mass/lidar/obstacle_points_dl')
    p.add_argument('--obstacle-prob-threshold', type=float, default=0.5)
    return p.parse_args()


def main():
    args = parse_args()
    args.model = str(Path(args.model).expanduser())

    rclpy.init()
    node = ObstacleInferenceNode(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
