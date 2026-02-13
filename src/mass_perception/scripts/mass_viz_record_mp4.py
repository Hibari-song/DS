#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Record MASS grid UI to MP4 from /mass/bpa_grid."""

from __future__ import annotations

import argparse
import heapq
import math
import time
from pathlib import Path

import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String


class SafePathPlanner:
    DIRECTIONS = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414),
    ]

    @staticmethod
    def plan(occ_grid, unk_grid, start, goal, impassable_threshold=0.7,
             unknown_cost_factor=3.0, occupied_cost_factor=10.0):
        rows, cols = occ_grid.shape
        sr, sc = np.clip(int(start[0]), 0, rows - 1), np.clip(int(start[1]), 0, cols - 1)
        gr, gc = np.clip(int(goal[0]), 0, rows - 1), np.clip(int(goal[1]), 0, cols - 1)

        if occ_grid[gr, gc] >= impassable_threshold:
            return [], float('inf')

        open_set = [(0.0, sr, sc)]
        g_cost = np.full((rows, cols), np.inf)
        g_cost[sr, sc] = 0.0
        came_from = {}
        closed = np.zeros((rows, cols), dtype=bool)

        def h(r, c):
            return math.hypot(r - gr, c - gc)

        while open_set:
            _, cr, cc = heapq.heappop(open_set)
            if cr == gr and cc == gc:
                path = [(gr, gc)]
                cur = (gr, gc)
                while cur in came_from:
                    cur = came_from[cur]
                    path.append(cur)
                path.reverse()
                return path, g_cost[gr, gc]

            if closed[cr, cc]:
                continue
            closed[cr, cc] = True

            for dr, dc, mc in SafePathPlanner.DIRECTIONS:
                nr, nc = cr + dr, cc + dc
                if nr < 0 or nr >= rows or nc < 0 or nc >= cols:
                    continue
                if closed[nr, nc]:
                    continue
                if occ_grid[nr, nc] >= impassable_threshold:
                    continue
                cell_cost = mc + occupied_cost_factor * occ_grid[nr, nc] + unknown_cost_factor * unk_grid[nr, nc]
                ng = g_cost[cr, cc] + cell_cost
                if ng < g_cost[nr, nc]:
                    g_cost[nr, nc] = ng
                    came_from[(nr, nc)] = (cr, cc)
                    heapq.heappush(open_set, (ng + h(nr, nc), nr, nc))
        return [], float('inf')


class RecorderNode(Node):
    def __init__(self):
        super().__init__('mass_viz_record_mp4')
        self.rows = 50
        self.cols = 50
        self.res = 2.0
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vyaw = 0.0
        self.bpa_occ = np.zeros((50, 50), dtype=np.float32)
        self.bpa_free = np.zeros((50, 50), dtype=np.float32)
        self.bpa_unk = np.ones((50, 50), dtype=np.float32)
        self.sensor_health = 'Waiting sensor data...'
        self.data_received = False

        self.create_subscription(Float32MultiArray, '/mass/bpa_grid', self._bpa_cb, 10)
        self.create_subscription(String, '/mass/sensor_health', self._health_cb, 10)

    def _health_cb(self, msg):
        self.sensor_health = msg.data

    def _bpa_cb(self, msg):
        d = msg.data
        if len(d) < 8:
            return
        rows, cols = int(d[0]), int(d[1])
        expected = 8 + rows * cols * 3
        if len(d) < expected:
            return
        bpa = np.array(d[8:expected], dtype=np.float32).reshape(rows, cols, 3)

        self.rows, self.cols = rows, cols
        self.res = float(d[2])
        self.origin_x, self.origin_y = float(d[3]), float(d[4])
        self.vx, self.vy, self.vyaw = float(d[5]), float(d[6]), float(d[7])
        self.bpa_occ = bpa[:, :, 0]
        self.bpa_free = bpa[:, :, 1]
        self.bpa_unk = bpa[:, :, 2]
        self.data_received = True


class UIRenderer:
    def __init__(self, width=1280, height=720):
        dpi = 100
        self.width = int(width)
        self.height = int(height)
        self.fig = plt.figure(figsize=(self.width / dpi, self.height / dpi), dpi=dpi)
        self.fig.patch.set_facecolor('#0f1923')
        gs = gridspec.GridSpec(2, 4, figure=self.fig, height_ratios=[0.10, 0.90], width_ratios=[1, 1, 1, 0.40], hspace=0.10, wspace=0.12)

        self.ax_title = self.fig.add_subplot(gs[0, :])
        self.ax_title.set_facecolor('#0f1923')
        self.ax_title.axis('off')
        self.title = self.ax_title.text(
            0.5, 0.5, 'MASS Grid UI Recording',
            transform=self.ax_title.transAxes, ha='center', va='center',
            fontsize=16, fontweight='bold', color='#d0d8ff'
        )

        self.ax = self.fig.add_subplot(gs[1, 0:3])
        self.ax.set_facecolor('#0d1117')
        blank = np.zeros((50, 50, 4), dtype=np.float32)
        blank[:, :, 3] = 0.3
        self.im = self.ax.imshow(blank, origin='lower', aspect='equal', extent=[0, 50, 0, 50], interpolation='nearest')
        self.path_line, = self.ax.plot([], [], color='#00e5ff', linewidth=2.5, alpha=0.95, label='safe path')
        self.ship_mk, = self.ax.plot([], [], 'w^', markersize=12, markeredgecolor='#00e5ff', markeredgewidth=1.6, label='vessel')
        self.goal_mk, = self.ax.plot([], [], marker='*', color='#ff4466', markersize=14, markeredgecolor='#ffdd00', markeredgewidth=1, label='goal')
        self.ax.set_title('Risk Grid (50x50)', fontsize=12, color='#a0b0d0', pad=8)
        self.ax.grid(True, alpha=0.12, color='#405070', linewidth=0.5)
        self.ax.legend(loc='upper left', fontsize=9, facecolor='#141e2e', edgecolor='#304060', labelcolor='#c0d0ff')
        self.ax.set_xlabel('col index')
        self.ax.set_ylabel('row index')

        self.ax_info = self.fig.add_subplot(gs[1, 3])
        self.ax_info.set_facecolor('#121d2e')
        self.ax_info.axis('off')
        self.ax_info.set_title('Stats', fontsize=12, color='#a0b0d0', pad=8)
        self.t_safe = self.ax_info.text(0.06, 0.92, '', transform=self.ax_info.transAxes, fontsize=10, color='#22cc55', va='top')
        self.t_dng = self.ax_info.text(0.06, 0.84, '', transform=self.ax_info.transAxes, fontsize=10, color='#dd4455', va='top')
        self.t_unk = self.ax_info.text(0.06, 0.76, '', transform=self.ax_info.transAxes, fontsize=10, color='#778899', va='top')
        self.t_wrn = self.ax_info.text(0.06, 0.68, '', transform=self.ax_info.transAxes, fontsize=10, color='#ccbb22', va='top')
        self.t_path = self.ax_info.text(0.06, 0.60, '', transform=self.ax_info.transAxes, fontsize=10, color='#00ccdd', va='top')
        self.t_pose = self.ax_info.text(0.06, 0.52, '', transform=self.ax_info.transAxes, fontsize=10, color='#dddddd', va='top')
        self.t_health = self.ax_info.text(0.06, 0.30, '', transform=self.ax_info.transAxes, fontsize=8.5, color='#7fa0c0', va='top')

    def _frame_from_canvas(self):
        self.fig.canvas.draw()
        buf = np.frombuffer(self.fig.canvas.buffer_rgba(), dtype=np.uint8)
        w, h = self.fig.canvas.get_width_height()
        rgba = buf.reshape((h, w, 4))
        rgb = rgba[:, :, :3]
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

    def render(self, node: RecorderNode, elapsed_sec: float):
        rows, cols = node.rows, node.cols
        occ = node.bpa_occ
        fre = node.bpa_free
        unk = node.bpa_unk

        rgba = np.zeros((rows, cols, 4), dtype=np.float32)
        m_unk = unk > 0.7
        m_dng = (~m_unk) & (occ > 0.5)
        m_saf = (~m_unk) & (~m_dng) & (fre > 0.5)
        m_wrn = (~m_unk) & (~m_dng) & (~m_saf)

        rgba[m_unk] = [0.47, 0.53, 0.60, 0.72]
        rgba[m_dng, 0] = 0.35 + 0.65 * np.clip(occ[m_dng], 0, 1)
        rgba[m_dng, 1] = 0.04
        rgba[m_dng, 2] = 0.08
        rgba[m_dng, 3] = 0.92
        rgba[m_saf, 0] = 0.04
        rgba[m_saf, 1] = 0.28 + 0.65 * np.clip(fre[m_saf], 0, 1)
        rgba[m_saf, 2] = 0.12
        rgba[m_saf, 3] = 0.88
        rgba[m_wrn] = [0.72, 0.68, 0.05, 0.75]
        self.im.set_data(rgba)
        self.im.set_extent([0, cols, 0, rows])

        sc = np.clip(int((node.vx - node.origin_x) / node.res), 0, cols - 1)
        sr = np.clip(int((node.vy - node.origin_y) / node.res), 0, rows - 1)
        gx = node.vx + 80.0 * math.cos(node.vyaw)
        gy = node.vy + 80.0 * math.sin(node.vyaw)
        gc = np.clip(int((gx - node.origin_x) / node.res), 0, cols - 1)
        gr = np.clip(int((gy - node.origin_y) / node.res), 0, rows - 1)
        path, _ = SafePathPlanner.plan(occ, unk, (sr, sc), (gr, gc))

        if path:
            self.path_line.set_data([p[1] + 0.5 for p in path], [p[0] + 0.5 for p in path])
            self.goal_mk.set_data([path[-1][1] + 0.5], [path[-1][0] + 0.5])
        else:
            self.path_line.set_data([], [])
            self.goal_mk.set_data([], [])

        ship_c = (node.vx - node.origin_x) / node.res + 0.5
        ship_r = (node.vy - node.origin_y) / node.res + 0.5
        self.ship_mk.set_data([ship_c], [ship_r])

        n_safe = int(m_saf.sum())
        n_dng = int(m_dng.sum())
        n_unk = int(m_unk.sum())
        n_wrn = int(m_wrn.sum())
        path_len = len(path) * node.res if path else 0.0

        self.title.set_text(f'MASS Grid UI Recording  t={elapsed_sec:5.1f}s')
        self.t_safe.set_text(f'safe cells:   {n_safe}')
        self.t_dng.set_text(f'danger cells: {n_dng}')
        self.t_unk.set_text(f'unknown:      {n_unk}')
        self.t_wrn.set_text(f'warning:      {n_wrn}')
        self.t_path.set_text('path length:  %.1f m' % path_len if path else 'path length:  no path')
        self.t_pose.set_text(f'pose: ({node.vx:.1f}, {node.vy:.1f})')
        short = node.sensor_health.replace(' | ', '\n')
        if len(short) > 190:
            short = short[:190] + '...'
        self.t_health.set_text('sensor health:\n' + short)

        return self._frame_from_canvas()


def main():
    parser = argparse.ArgumentParser(description='Record MASS UI grid to MP4')
    parser.add_argument('--out', default='~/vrx_ws/src/mass_perception/results/ui_videos/mass_grid_record.mp4')
    parser.add_argument('--duration', type=float, default=20.0)
    parser.add_argument('--fps', type=float, default=5.0)
    parser.add_argument('--topic-timeout', type=float, default=20.0)
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    args = parser.parse_args()

    out_path = Path(args.out).expanduser()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = RecorderNode()

    try:
        t0 = time.time()
        while rclpy.ok() and (time.time() - t0) < args.topic_timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.data_received:
                break
        if not node.data_received:
            raise RuntimeError(f'No /mass/bpa_grid received within {args.topic_timeout:.1f}s')

        renderer = UIRenderer(width=args.width, height=args.height)
        writer = cv2.VideoWriter(
            str(out_path),
            cv2.VideoWriter_fourcc(*'mp4v'),
            float(args.fps),
            (renderer.width, renderer.height),
        )
        if not writer.isOpened():
            raise RuntimeError(f'Failed to open video writer for {out_path}')

        start = time.time()
        frame_count = 0
        frame_interval = 1.0 / max(0.1, float(args.fps))
        next_ts = start

        while rclpy.ok():
            now = time.time()
            if now - start >= args.duration:
                break

            rclpy.spin_once(node, timeout_sec=0.01)

            if now < next_ts:
                time.sleep(min(0.01, next_ts - now))
                continue

            frame = renderer.render(node, elapsed_sec=now - start)
            writer.write(frame)
            frame_count += 1
            next_ts += frame_interval

        writer.release()
        plt.close(renderer.fig)
        print(f'Recorded frames: {frame_count}')
        print(f'Video saved: {out_path}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
