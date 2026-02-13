#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Capture one MASS grid UI snapshot from /mass/bpa_grid."""

import argparse
import math
import time
import heapq
from pathlib import Path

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


class SnapshotNode(Node):
    def __init__(self):
        super().__init__('mass_viz_snapshot')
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
        self.sensor_health = '等待传感器数据...'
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


def render_snapshot(node: SnapshotNode, out_path: Path):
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

    sc = np.clip(int((node.vx - node.origin_x) / node.res), 0, cols - 1)
    sr = np.clip(int((node.vy - node.origin_y) / node.res), 0, rows - 1)
    gx = node.vx + 80.0 * math.cos(node.vyaw)
    gy = node.vy + 80.0 * math.sin(node.vyaw)
    gc = np.clip(int((gx - node.origin_x) / node.res), 0, cols - 1)
    gr = np.clip(int((gy - node.origin_y) / node.res), 0, rows - 1)
    path, _ = SafePathPlanner.plan(occ, unk, (sr, sc), (gr, gc))

    fig = plt.figure(figsize=(15, 10), dpi=120)
    fig.patch.set_facecolor('#0f1923')
    gs = gridspec.GridSpec(2, 4, figure=fig, height_ratios=[0.08, 0.92], width_ratios=[1, 1, 1, 0.38], hspace=0.10, wspace=0.12)

    ax_title = fig.add_subplot(gs[0, :])
    ax_title.set_facecolor('#0f1923')
    ax_title.axis('off')
    ax_title.text(
        0.5, 0.5,
        'MASS 多源协同感知系统 — 风险栅格地图快照',
        transform=ax_title.transAxes, ha='center', va='center',
        fontsize=16, fontweight='bold', color='#d0d8ff')

    ax = fig.add_subplot(gs[1, 0:3])
    ax.set_facecolor('#0d1117')
    ax.imshow(rgba, origin='lower', aspect='equal', extent=[0, cols, 0, rows], interpolation='nearest')

    if path:
        ax.plot([p[1] + 0.5 for p in path], [p[0] + 0.5 for p in path], color='#00e5ff', linewidth=2.5, alpha=0.95, label='最优安全路径')
        ax.plot([path[-1][1] + 0.5], [path[-1][0] + 0.5], marker='*', color='#ff4466', markersize=14, markeredgecolor='#ffdd00', markeredgewidth=1, label='目标点')

    ship_c = (node.vx - node.origin_x) / node.res + 0.5
    ship_r = (node.vy - node.origin_y) / node.res + 0.5
    ax.plot([ship_c], [ship_r], 'w^', markersize=12, markeredgecolor='#00e5ff', markeredgewidth=1.6, label='本船位置')
    ax.set_title('实时风险栅格地图 (50×50)', fontsize=12, color='#a0b0d0', pad=8)
    ax.grid(True, alpha=0.12, color='#405070', linewidth=0.5)
    ax.legend(loc='upper left', fontsize=9, facecolor='#141e2e', edgecolor='#304060', labelcolor='#c0d0ff')
    ax.set_xlabel('列索引')
    ax.set_ylabel('行索引')

    ax_info = fig.add_subplot(gs[1, 3])
    ax_info.set_facecolor('#121d2e')
    ax_info.axis('off')
    ax_info.set_title('信息面板', fontsize=12, color='#a0b0d0', pad=8)

    n_safe = int(m_saf.sum())
    n_dng = int(m_dng.sum())
    n_unk = int(m_unk.sum())
    n_wrn = int(m_wrn.sum())
    path_len_m = len(path) * node.res if path else 0.0

    lines = [
        ('安全栅格', f'{n_safe}', '#22cc55'),
        ('危险栅格', f'{n_dng}', '#dd4455'),
        ('未知栅格', f'{n_unk}', '#778899'),
        ('警戒栅格', f'{n_wrn}', '#ccbb22'),
        ('路径长度', f'{path_len_m:.1f} m' if path else '无可行路径', '#00ccdd'),
        ('船舶坐标', f'({node.vx:.1f}, {node.vy:.1f})', '#ffffff'),
    ]
    y = 0.92
    for k, v, c in lines:
        ax_info.text(0.06, y, f'{k}: {v}', transform=ax_info.transAxes, fontsize=9.5, color=c, va='top')
        y -= 0.08

    short_health = node.sensor_health.replace(' | ', '\n')
    if len(short_health) > 180:
        short_health = short_health[:180] + '...'
    ax_info.text(0.06, 0.25, '传感器状态:', transform=ax_info.transAxes, fontsize=9, color='#8fb0d0', va='top')
    ax_info.text(0.06, 0.22, short_health, transform=ax_info.transAxes, fontsize=8, color='#7fa0c0', va='top')

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(out_path), dpi=140, bbox_inches='tight')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description='Capture MASS grid UI snapshot')
    parser.add_argument('--out', default='~/vrx_ws/src/mass_perception/results/ui_snapshots/mass_grid_snapshot.png')
    parser.add_argument('--timeout', type=float, default=20.0)
    args = parser.parse_args()

    out_path = Path(args.out).expanduser()

    rclpy.init()
    node = SnapshotNode()

    t0 = time.time()
    try:
        while rclpy.ok() and (time.time() - t0) < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.data_received:
                break

        if not node.data_received:
            raise RuntimeError(f'No /mass/bpa_grid received within {args.timeout:.1f}s')

        render_snapshot(node, out_path)
        print(f'Snapshot saved: {out_path}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
