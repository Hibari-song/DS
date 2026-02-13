#!/usr/bin/env python3
"""Move dynamic obstacle boats in Gazebo and publish world-frame truth."""

import argparse
import math
import subprocess
import time
from dataclasses import dataclass

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float32MultiArray


@dataclass
class DynamicTarget:
    name: str
    cx: float
    cy: float
    ax: float
    ay: float
    omega: float
    phase: float
    z: float
    radius: float


class DynamicTargetController(Node):
    def __init__(self, args):
        super().__init__('dynamic_target_controller')
        self.args = args
        self.rng = np.random.default_rng(args.seed)

        self.targets = [
            DynamicTarget('mass_dyn_boat_1', -450.0, 120.0, 18.0, 10.0, 0.045, 0.0, 1.2, 12.0),
            DynamicTarget('mass_dyn_boat_2', -610.0, 140.0, 14.0, 18.0, 0.038, 0.7, 1.2, 12.0),
            DynamicTarget('mass_dyn_boat_3', -470.0, 210.0, 22.0, 12.0, 0.033, 1.4, 1.2, 12.0),
            DynamicTarget('mass_dyn_boat_4', -640.0, 80.0, 16.0, 22.0, 0.036, 2.2, 1.2, 12.0),
            DynamicTarget('mass_dyn_boat_5', -560.0, 250.0, 20.0, 16.0, 0.031, 2.8, 1.2, 12.0),
            DynamicTarget('mass_dyn_boat_6', -700.0, 150.0, 24.0, 11.0, 0.029, 3.5, 1.2, 12.0),
        ]

        # Mild randomized phase perturbation for multi-run statistics.
        for t in self.targets:
            t.phase += float(self.rng.uniform(-0.35, 0.35))

        self.pub = self.create_publisher(Float32MultiArray, args.truth_topic, 10)
        self.srv = f'/world/{args.world_name}/set_pose_vector'

        self.t0 = time.time()
        self.timer = self.create_timer(1.0 / args.rate_hz, self.on_timer)
        self.last_log = 0.0

        self.get_logger().info(
            f"world={args.world_name}, service={self.srv}, rate={args.rate_hz:.2f}Hz, seed={args.seed}"
        )

    def _state_at(self, t: float, target: DynamicTarget):
        a = target.omega * t + target.phase
        x = target.cx + target.ax * math.cos(a)
        y = target.cy + target.ay * math.sin(a)

        dx = -target.ax * target.omega * math.sin(a)
        dy = target.ay * target.omega * math.cos(a)
        yaw = math.atan2(dy, dx)

        qz = math.sin(0.5 * yaw)
        qw = math.cos(0.5 * yaw)
        return x, y, yaw, qz, qw

    def _build_pose_vector_req(self, t: float):
        chunks = []
        truth = []
        for target in self.targets:
            x, y, _, qz, qw = self._state_at(t, target)
            chunks.append(
                'pose: {'
                f'name: "{target.name}" '
                f'position: {{x: {x:.6f} y: {y:.6f} z: {target.z:.6f}}} '
                f'orientation: {{x: 0.0 y: 0.0 z: {qz:.8f} w: {qw:.8f}}}'
                '}'
            )
            truth.extend([x, y, target.radius])
        return ' '.join(chunks), truth

    def on_timer(self):
        t = time.time() - self.t0
        req, truth = self._build_pose_vector_req(t)

        cmd = [
            'gz', 'service',
            '-s', self.srv,
            '--reqtype', 'gz.msgs.Pose_V',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', str(int(self.args.timeout_ms)),
            '--req', req,
        ]

        ok = False
        try:
            proc = subprocess.run(cmd, check=False, capture_output=True, text=True)
            ok = (proc.returncode == 0)
            if not ok and self.args.verbose:
                self.get_logger().warn(f'set_pose failed: rc={proc.returncode} stderr={proc.stderr.strip()}')
        except Exception as e:
            if self.args.verbose:
                self.get_logger().warn(f'set_pose exception: {e}')

        msg = Float32MultiArray()
        msg.data = [float(v) for v in truth]
        try:
            self.pub.publish(msg)
        except Exception:
            return

        now = time.time()
        if now - self.last_log > 2.0:
            self.get_logger().info(f'published {len(self.targets)} dynamic targets, set_pose_ok={ok}')
            self.last_log = now


def parse_args():
    p = argparse.ArgumentParser(description='Dynamic obstacle motion controller for VRX')
    p.add_argument('--world-name', default='sydney_regatta_dynamic_dense')
    p.add_argument('--truth-topic', default='/mass/dynamic_obstacles_world')
    p.add_argument('--rate-hz', type=float, default=1.5)
    p.add_argument('--timeout-ms', type=int, default=250)
    p.add_argument('--seed', type=int, default=7)
    p.add_argument('--verbose', action='store_true')
    return p.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = DynamicTargetController(args)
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
