#!/usr/bin/env python3
"""Adaptive waypoint patrol controller for VRX WAM-V (ROS2 + Gazebo)."""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64, String


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def wrap_pi(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def geodetic_to_local_xy(
    lat: float, lon: float, lat0: float, lon0: float
) -> Tuple[float, float]:
    # Equirectangular projection around local origin.
    r = 6378137.0
    latr = math.radians(lat)
    lonr = math.radians(lon)
    lat0r = math.radians(lat0)
    lon0r = math.radians(lon0)
    x = (lonr - lon0r) * math.cos(0.5 * (latr + lat0r)) * r
    y = (latr - lat0r) * r
    return x, y


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


class WamvAdaptivePatrol(Node):
    def __init__(self, args):
        super().__init__('wamv_adaptive_patrol')
        self.args = args
        self.waypoints = self._parse_waypoints(args.waypoints)
        if not self.waypoints:
            raise RuntimeError('No patrol waypoints configured')

        self.pub_left_thrust = self.create_publisher(
            Float64, '/wamv/thrusters/left/thrust', 10
        )
        self.pub_right_thrust = self.create_publisher(
            Float64, '/wamv/thrusters/right/thrust', 10
        )
        self.pub_left_pos = self.create_publisher(
            Float64, '/wamv/thrusters/left/pos', 10
        )
        self.pub_right_pos = self.create_publisher(
            Float64, '/wamv/thrusters/right/pos', 10
        )
        self.pub_state = self.create_publisher(String, '/mass/wamv_patrol_state', 10)

        self.create_subscription(NavSatFix, '/wamv/sensors/gps/gps/fix', self._gps_cb, 20)
        self.create_subscription(Imu, '/wamv/sensors/imu/imu/data', self._imu_cb, 20)

        self.lat0: Optional[float] = None
        self.lon0: Optional[float] = None
        self.pose: Optional[Pose2D] = None
        self.last_xy: Optional[Tuple[float, float]] = None
        self.last_xy_time: Optional[float] = None
        self.last_yaw: Optional[float] = None
        self.last_yaw_time: Optional[float] = None
        self.yaw_rate_est = 0.0
        self.gps_count = 0

        self.wp_idx = 0
        self.start_time = time.time()
        self.last_log_time = 0.0

        # Sea/weather adaptive scaling for a single controller across conditions.
        sea_scale = {
            0: 1.00,
            1: 0.95,
            2: 0.86,
            3: 0.76,
            4: 0.64,
            5: 0.52,
            6: 0.42,
        }
        weather_scale = {
            0: 1.00,  # clear
            1: 0.90,  # light fog
            2: 0.76,  # dense fog
            3: 0.84,  # rain
            4: 0.70,  # heavy rain
            5: 0.58,  # snow
        }
        s = sea_scale.get(int(args.sea_state), 0.76)
        w = weather_scale.get(int(args.weather_condition), 0.84)
        self.env_scale = clamp(s * w, 0.35, 1.0)

        hz = float(args.rate_hz)
        self.timer = self.create_timer(1.0 / max(1.0, hz), self._on_timer)

        self.get_logger().info(
            f'patrol waypoints={len(self.waypoints)}, sea_state={args.sea_state}, '
            f'weather={args.weather_condition}, env_scale={self.env_scale:.2f}'
        )

    @staticmethod
    def _parse_waypoints(spec: str) -> List[Tuple[float, float]]:
        waypoints = []
        for token in spec.split(','):
            token = token.strip()
            if not token:
                continue
            parts = token.split(':')
            if len(parts) != 2:
                continue
            try:
                x = float(parts[0])
                y = float(parts[1])
            except ValueError:
                continue
            waypoints.append((x, y))
        return waypoints

    def _gps_cb(self, msg: NavSatFix):
        if self.lat0 is None or self.lon0 is None:
            self.lat0 = float(msg.latitude)
            self.lon0 = float(msg.longitude)

        x, y = geodetic_to_local_xy(
            float(msg.latitude), float(msg.longitude), self.lat0, self.lon0
        )
        now = time.time()
        yaw_from_track = None
        if self.last_xy is not None and self.last_xy_time is not None:
            dt = max(1e-3, now - self.last_xy_time)
            dx = x - self.last_xy[0]
            dy = y - self.last_xy[1]
            if math.hypot(dx, dy) > 0.03:
                yaw_from_track = math.atan2(dy, dx)
            if self.pose is not None and yaw_from_track is not None and self.last_yaw_time is not None:
                dyaw = wrap_pi(yaw_from_track - self.pose.yaw)
                self.yaw_rate_est = clamp(dyaw / dt, -1.5, 1.5)

        if self.pose is None:
            yaw0 = yaw_from_track if yaw_from_track is not None else 0.0
            self.pose = Pose2D(x=x, y=y, yaw=yaw0)
        else:
            yaw = self.pose.yaw
            if yaw_from_track is not None and self.last_yaw_time is not None:
                # Blend GPS track heading slowly as drift correction.
                yaw = wrap_pi(0.92 * yaw + 0.08 * yaw_from_track)
            self.pose = Pose2D(x=x, y=y, yaw=yaw)

        self.last_xy = (x, y)
        self.last_xy_time = now
        self.gps_count += 1

    def _imu_cb(self, msg: Imu):
        if self.pose is None:
            return
        now = time.time()
        yaw = quat_to_yaw(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )
        if self.last_yaw is not None and self.last_yaw_time is not None:
            dt = max(1e-3, now - self.last_yaw_time)
            self.yaw_rate_est = clamp(wrap_pi(yaw - self.last_yaw) / dt, -2.0, 2.0)
        self.last_yaw = yaw
        self.last_yaw_time = now
        self.pose = Pose2D(x=self.pose.x, y=self.pose.y, yaw=yaw)

    def _publish_cmd(self, left_thrust: float, right_thrust: float, left_pos: float, right_pos: float):
        tl = Float64()
        tr = Float64()
        pl = Float64()
        pr = Float64()
        tl.data = float(left_thrust)
        tr.data = float(right_thrust)
        pl.data = float(left_pos)
        pr.data = float(right_pos)
        self.pub_left_thrust.publish(tl)
        self.pub_right_thrust.publish(tr)
        self.pub_left_pos.publish(pl)
        self.pub_right_pos.publish(pr)

    def _publish_state(self, text: str):
        msg = String()
        msg.data = text
        self.pub_state.publish(msg)

    def _waypoint_target(self) -> Tuple[float, float]:
        return self.waypoints[self.wp_idx]

    def _advance_waypoint(self):
        if self.wp_idx + 1 < len(self.waypoints):
            self.wp_idx += 1
        elif self.args.loop:
            self.wp_idx = 0

    def _on_timer(self):
        if self.pose is None:
            self._publish_cmd(0.0, 0.0, 0.0, 0.0)
            self._publish_state('waiting_gps')
            return

        tx, ty = self._waypoint_target()
        dx = tx - self.pose.x
        dy = ty - self.pose.y
        dist = math.hypot(dx, dy)
        desired_yaw = math.atan2(dy, dx)
        yaw_err = wrap_pi(desired_yaw - self.pose.yaw)

        if dist < self.args.arrival_radius_m:
            old = self.wp_idx
            self._advance_waypoint()
            if self.wp_idx != old:
                tx, ty = self._waypoint_target()
                dx = tx - self.pose.x
                dy = ty - self.pose.y
                dist = math.hypot(dx, dy)
                desired_yaw = math.atan2(dy, dx)
                yaw_err = wrap_pi(desired_yaw - self.pose.yaw)

        # Adaptive cruise thrust and yaw control.
        dist_gain = clamp(dist / max(1.0, self.args.lookahead_m), 0.25, 1.0)
        thrust_base = self.args.cruise_thrust * self.env_scale * dist_gain
        thrust_base = clamp(thrust_base, 0.0, self.args.max_thrust)

        kp_yaw = self.args.yaw_kp / max(0.35, self.env_scale)
        kd_yaw = self.args.yaw_kd / max(0.35, self.env_scale)
        yaw_ctrl = kp_yaw * yaw_err - kd_yaw * self.yaw_rate_est
        yaw_ctrl = clamp(yaw_ctrl, -self.args.max_delta_thrust, self.args.max_delta_thrust)

        left_pos = 0.0
        right_pos = 0.0
        if abs(yaw_err) > 1.1:
            # Sharp turn: reduce forward thrust and use differential moment.
            thrust_base = 0.25 * thrust_base
            if yaw_err > 0.0:
                left_pos, right_pos = -0.12, -0.12
            else:
                left_pos, right_pos = 0.12, 0.12

        left = clamp(thrust_base - yaw_ctrl, -self.args.max_thrust, self.args.max_thrust)
        right = clamp(thrust_base + yaw_ctrl, -self.args.max_thrust, self.args.max_thrust)

        self._publish_cmd(left, right, left_pos, right_pos)

        elapsed = time.time() - self.start_time
        self._publish_state(
            f'wp={self.wp_idx+1}/{len(self.waypoints)} dist={dist:.1f}m '
            f'yaw_err={yaw_err:.2f} left={left:.1f} right={right:.1f} env_scale={self.env_scale:.2f}'
        )

        if time.time() - self.last_log_time > 1.5:
            self.get_logger().info(
                f't={elapsed:5.1f}s wp={self.wp_idx+1}/{len(self.waypoints)} '
                f'pos=({self.pose.x:6.1f},{self.pose.y:6.1f}) dist={dist:5.1f} '
                f'yaw_err={yaw_err:5.2f} cmd=({left:6.1f},{right:6.1f}) gps={self.gps_count}'
            )
            self.last_log_time = time.time()

        if self.args.max_duration_s > 0.0 and elapsed > self.args.max_duration_s:
            self.get_logger().info('max duration reached, stopping patrol')
            self._publish_cmd(0.0, 0.0, 0.0, 0.0)
            raise ExternalShutdownException()

    def stop(self):
        self._publish_cmd(0.0, 0.0, 0.0, 0.0)


def parse_args():
    p = argparse.ArgumentParser(description='WAM-V adaptive waypoint patrol (GPS+IMU closed-loop)')
    p.add_argument('--waypoints', default='40:0,60:30,30:60,-20:40,-30:0,0:-20')
    p.add_argument('--loop', action='store_true')
    p.add_argument('--arrival-radius-m', type=float, default=8.0)
    p.add_argument('--lookahead-m', type=float, default=60.0)
    p.add_argument('--rate-hz', type=float, default=10.0)
    p.add_argument('--cruise-thrust', type=float, default=520.0)
    p.add_argument('--max-thrust', type=float, default=1200.0)
    p.add_argument('--max-delta-thrust', type=float, default=420.0)
    p.add_argument('--yaw-kp', type=float, default=240.0)
    p.add_argument('--yaw-kd', type=float, default=90.0)
    p.add_argument('--sea-state', type=int, default=2)
    p.add_argument('--weather-condition', type=int, default=0)
    p.add_argument('--max-duration-s', type=float, default=0.0)
    return p.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = WamvAdaptivePatrol(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
