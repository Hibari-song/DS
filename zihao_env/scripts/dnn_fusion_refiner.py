#!/usr/bin/env python3
import argparse
import os
import time
from collections import deque

import numpy as np

try:
    import torch
except Exception:
    torch = None

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid

from fusion_refiner_model import FusionRefinerNet


def _relu(x):
    return np.maximum(0.0, x)


def _sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))


class DnnFusionRefiner(Node):
    def __init__(self, model_path, input_topic, output_topic, unknown_threshold,
                 history, device):
        super().__init__("dnn_fusion_refiner")
        self.model_path = model_path
        self.input_topic = input_topic
        self.output_topic = output_topic
        self.unknown_threshold = unknown_threshold
        self.history = max(1, history)
        self.device = device
        self._model = None
        self._scripted = None
        self._npz_model = None
        self._model_mtime = 0.0
        self._last_warn = 0.0
        self._frames = deque(maxlen=self.history)

        self._load_model(force=True)

        self.sub = self.create_subscription(
            OccupancyGrid, self.input_topic, self._cb, 10
        )
        self.pub = self.create_publisher(OccupancyGrid, self.output_topic, 10)

    def _load_model(self, force=False):
        if torch is None and not self.model_path.endswith(".npz"):
            return
        try:
            mtime = os.path.getmtime(self.model_path)
        except OSError:
            if force:
                self.get_logger().warn(f"model not found: {self.model_path}")
            self._model = None
            self._scripted = None
            return

        if not force and mtime == self._model_mtime:
            return

        if self.model_path.endswith(".npz"):
            data = np.load(self.model_path)
            self._npz_model = {
                "W1": data["W1"].astype(np.float32),
                "b1": data["b1"].astype(np.float32),
                "W2": data["W2"].astype(np.float32),
                "b2": data["b2"].astype(np.float32),
                "W3": data["W3"].astype(np.float32),
                "b3": data["b3"].astype(np.float32),
                "patch": int(data.get("patch", 3)),
            }
            self._model = None
            self._scripted = None
        else:
            self._npz_model = None
            if self.model_path.endswith(".pt"):
                self._scripted = torch.jit.load(self.model_path, map_location=self.device)
                self._scripted.eval()
                self._model = None
            else:
                state = torch.load(self.model_path, map_location=self.device)
                in_ch = state.get("in_channels", None)
                if in_ch is None:
                    in_ch = self.history * 2
                model = FusionRefinerNet(in_channels=in_ch)
                model.load_state_dict(state["state_dict"] if "state_dict" in state else state)
                model.to(self.device)
                model.eval()
                self._model = model
                self._scripted = None

        self._model_mtime = mtime
        self.get_logger().info(f"loaded model: {self.model_path}")

    def _predict(self, x):
        if self._scripted is not None:
            return self._scripted(x)
        return self._model(x)

    def _predict_npz(self, x):
        # x shape: (C, H, W); use 3x3 patch MLP on mean channel
        if self._npz_model is None:
            return None
        W1 = self._npz_model["W1"]
        b1 = self._npz_model["b1"]
        W2 = self._npz_model["W2"]
        b2 = self._npz_model["b2"]
        W3 = self._npz_model["W3"]
        b3 = self._npz_model["b3"]

        # Use first value channel as base
        base = x[0]
        h, w = base.shape
        pad = 1
        padded = np.pad(base, pad, mode="edge")
        out = np.zeros_like(base, dtype=np.float32)
        for r in range(h):
            for c in range(w):
                patch = padded[r:r + 3, c:c + 3].reshape(1, -1)
                z1 = patch @ W1 + b1
                a1 = _relu(z1)
                z2 = a1 @ W2 + b2
                a2 = _relu(z2)
                z3 = a2 @ W3 + b3
                out[r, c] = float(_sigmoid(z3)[0, 0])
        return out

    def _cb(self, msg: OccupancyGrid):
        self._load_model()
        if torch is None and self._npz_model is None:
            now = time.time()
            if now - self._last_warn > 5.0:
                self.get_logger().warn("torch/model unavailable, passthrough")
                self._last_warn = now
            self.pub.publish(msg)
            return
        if torch is not None and (self._model is None and self._scripted is None and self._npz_model is None):
            now = time.time()
            if now - self._last_warn > 5.0:
                self.get_logger().warn("torch/model unavailable, passthrough")
                self._last_warn = now
            self.pub.publish(msg)
            return

        width = int(msg.info.width)
        height = int(msg.info.height)
        if width <= 0 or height <= 0:
            return

        data = np.array(msg.data, dtype=np.int16).reshape((height, width))
        self._frames.append(data)

        if len(self._frames) < self.history:
            self.pub.publish(msg)
            return

        stack = []
        for f in list(self._frames):
            unknown = (f < 0).astype(np.float32)
            val = np.where(unknown > 0, 50.0, f).astype(np.float32) / 100.0
            stack.append(val)
            stack.append(unknown)

        x = np.stack(stack, axis=0)

        if self._npz_model is not None:
            pred = self._predict_npz(x)
        else:
            x_t = torch.from_numpy(x).unsqueeze(0).to(self.device)
            with torch.no_grad():
                pred = self._predict(x_t).squeeze(0).squeeze(0).cpu().numpy()

        refined = (pred * 100.0).astype(np.int16)
        unknown_mask = (data < 0)
        if self.unknown_threshold > 0.0:
            refined = np.where(
                unknown_mask & (np.abs(pred - 0.5) < 0.1),
                -1,
                refined,
            )

        out_msg = OccupancyGrid()
        out_msg.header = msg.header
        out_msg.info = msg.info
        out_msg.data = refined.reshape(-1).tolist()
        self.pub.publish(out_msg)
def main():
    parser = argparse.ArgumentParser(description="DNN fusion refiner node")
    parser.add_argument("--model", required=True, help="Model path (.pt/.pth)")
    parser.add_argument("--input", default="/mass/risk_grid_map_local",
                        help="Input grid topic")
    parser.add_argument("--output", default="/mass/risk_grid_map_local_refined",
                        help="Output refined grid topic")
    parser.add_argument("--unknown-threshold", type=float, default=0.7,
                        help="Unknown tolerance")
    parser.add_argument("--history", type=int, default=3, help="History frames")
    parser.add_argument("--device", default="cuda" if torch and torch.cuda.is_available() else "cpu")
    args = parser.parse_args()

    model_path = os.path.expanduser(args.model)

    rclpy.init()
    node = DnnFusionRefiner(model_path, args.input, args.output,
                            args.unknown_threshold, args.history, args.device)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
