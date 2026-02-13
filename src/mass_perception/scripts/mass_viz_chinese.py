#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MASS 多源协同感知系统 — 中文风险栅格可视化 + A*安全路径规划

功能:
  1. 实时显示 50×50 风险栅格地图 (绿色=安全, 红色=危险, 灰色=未知)
  2. 显示每个栅格的 D-S 证据三元概率 (占用/空闲/未知)
  3. A* 算法规划避开危险区域的最优安全路径
  4. 船舶位置和航向实时跟踪

操作说明:
  - 鼠标悬停: 查看栅格详细BPA概率
  - 左键点击: 设置路径目标点
  - 右键点击: 清除目标点 (恢复默认前方目标)

作者: 宋梓豪 (SJTU)
日期: 2025-01
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import matplotlib.gridspec as gridspec
import matplotlib.patheffects as pe
import heapq
import threading
import math


# ============================================================
# 中文字体配置
# ============================================================
def setup_chinese_font():
    """配置 matplotlib 中文字体"""
    font_candidates = [
        'WenQuanYi Micro Hei',
        'WenQuanYi Zen Hei',
        'Noto Sans CJK SC',
        'Noto Sans CJK',
        'SimHei',
        'Microsoft YaHei',
        'AR PL UMing CN',
        'Droid Sans Fallback',
    ]
    available_fonts = {f.name for f in matplotlib.font_manager.fontManager.ttflist}

    for font in font_candidates:
        if font in available_fonts:
            plt.rcParams['font.sans-serif'] = [font, 'DejaVu Sans']
            plt.rcParams['axes.unicode_minus'] = False
            print(f'[MASS可视化] 使用中文字体: {font}')
            return font

    # 尝试搜索任何CJK字体
    for f in matplotlib.font_manager.fontManager.ttflist:
        if any(kw in f.name.lower() for kw in ['cjk', 'hei', 'song', 'ming', 'kai', 'wenquanyi']):
            plt.rcParams['font.sans-serif'] = [f.name, 'DejaVu Sans']
            plt.rcParams['axes.unicode_minus'] = False
            print(f'[MASS可视化] 使用中文字体: {f.name}')
            return f.name

    print('[MASS可视化] 警告: 未找到中文字体，部分文字可能显示异常')
    return None


setup_chinese_font()


# ============================================================
# A* 安全路径规划器
# ============================================================
class SafePathPlanner:
    """基于 A* 算法的海上安全路径规划"""

    # 8连通方向: (行偏移, 列偏移, 移动代价)
    DIRECTIONS = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414),
    ]

    @staticmethod
    def plan(occ_grid, unk_grid, start, goal,
             danger_threshold=0.5, impassable_threshold=0.7,
             unknown_cost_factor=3.0, occupied_cost_factor=10.0):
        """
        A* 路径搜索

        Args:
            occ_grid: 占用概率栅格 [rows, cols]
            unk_grid: 未知概率栅格 [rows, cols]
            start: 起点 (row, col)
            goal:  终点 (row, col)

        Returns:
            path: [(row, col), ...] 路径点列表
            cost: 总代价
        """
        rows, cols = occ_grid.shape
        sr, sc = np.clip(int(start[0]), 0, rows - 1), np.clip(int(start[1]), 0, cols - 1)
        gr, gc = np.clip(int(goal[0]), 0, rows - 1), np.clip(int(goal[1]), 0, cols - 1)

        # 目标不可达时寻找附近安全点
        if occ_grid[gr, gc] >= impassable_threshold:
            best, best_d = None, 1e9
            for r in range(max(0, gr - 8), min(rows, gr + 9)):
                for c in range(max(0, gc - 8), min(cols, gc + 9)):
                    if occ_grid[r, c] < danger_threshold:
                        d = abs(r - gr) + abs(c - gc)
                        if d < best_d:
                            best_d, best = d, (r, c)
            if best:
                gr, gc = best
            else:
                return [], float('inf')

        # A*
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

    @staticmethod
    def smooth(path, iterations=3):
        """路径平滑"""
        if len(path) < 3:
            return path
        s = [list(p) for p in path]
        for _ in range(iterations):
            for i in range(1, len(s) - 1):
                s[i][0] = 0.5 * s[i][0] + 0.25 * (s[i - 1][0] + s[i + 1][0])
                s[i][1] = 0.5 * s[i][1] + 0.25 * (s[i - 1][1] + s[i + 1][1])
        return [(p[0], p[1]) for p in s]


# ============================================================
# MASS 可视化 ROS2 节点
# ============================================================
class MASSVisualizer(Node):
    def __init__(self):
        super().__init__('mass_visualizer')

        self.rows = 50
        self.cols = 50
        self.res = 2.0
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vyaw = 0.0

        self.bpa_occ = np.zeros((50, 50))
        self.bpa_free = np.zeros((50, 50))
        self.bpa_unk = np.ones((50, 50))

        self.data_received = False
        self.sensor_health = '等待传感器数据...'
        self.path = []
        self.path_cost = 0.0
        self.goal = None          # 用户点击目标 (row, col)
        self.lock = threading.Lock()

        self.bpa_sub = self.create_subscription(
            Float32MultiArray, '/mass/bpa_grid', self._bpa_cb, 10)
        self.health_sub = self.create_subscription(
            String, '/mass/sensor_health', self._health_cb, 10)

        self.get_logger().info('MASS 中文可视化节点已启动 — 等待 /mass/bpa_grid 数据')

    # ---- 回调 ----
    def _bpa_cb(self, msg):
        d = msg.data
        self.get_logger().info(f'收到BPA数据: len={len(d)}', throttle_duration_sec=5.0)
        if len(d) < 8:
            return
        rows, cols = int(d[0]), int(d[1])
        expected = 8 + rows * cols * 3
        if len(d) < expected:
            self.get_logger().warn(f'数据长度不足: {len(d)} < {expected}')
            return

        bpa = np.array(d[8:expected], dtype=np.float32).reshape(rows, cols, 3)

        with self.lock:
            self.rows, self.cols = rows, cols
            self.res = d[2]
            self.origin_x, self.origin_y = d[3], d[4]
            self.vx, self.vy, self.vyaw = d[5], d[6], d[7]
            self.bpa_occ = bpa[:, :, 0]
            self.bpa_free = bpa[:, :, 1]
            self.bpa_unk = bpa[:, :, 2]
            self.data_received = True

        self._replan()

    def _health_cb(self, msg):
        with self.lock:
            self.sensor_health = msg.data

    def _replan(self):
        with self.lock:
            occ = self.bpa_occ.copy()
            unk = self.bpa_unk.copy()
            rows, cols = self.rows, self.cols
            vx, vy, vyaw = self.vx, self.vy, self.vyaw
            ox, oy, res = self.origin_x, self.origin_y, self.res

        # 船舶栅格坐标
        sc = np.clip(int((vx - ox) / res), 0, cols - 1)
        sr = np.clip(int((vy - oy) / res), 0, rows - 1)

        # 目标
        if self.goal is not None:
            gr, gc = self.goal
        else:
            fwd = 80.0
            gx = vx + fwd * math.cos(vyaw)
            gy = vy + fwd * math.sin(vyaw)
            gc = np.clip(int((gx - ox) / res), 0, cols - 1)
            gr = np.clip(int((gy - oy) / res), 0, rows - 1)

        path, cost = SafePathPlanner.plan(occ, unk, (sr, sc), (gr, gc))
        if path:
            path = SafePathPlanner.smooth(path)

        with self.lock:
            self.path = path
            self.path_cost = cost


# ============================================================
# matplotlib 可视化界面
# ============================================================
def build_ui(node):
    """构建中文可视化界面"""

    fig = plt.figure('MASS 多源协同感知系统', figsize=(15, 10))
    fig.patch.set_facecolor('#0f1923')

    gs = gridspec.GridSpec(
        3, 4, figure=fig,
        height_ratios=[0.05, 1, 0.07],
        width_ratios=[1, 1, 1, 0.38],
        hspace=0.12, wspace=0.12)

    # ---------- 标题 ----------
    ax_title = fig.add_subplot(gs[0, :])
    ax_title.set_facecolor('#0f1923')
    ax_title.axis('off')
    ax_title.text(
        0.5, 0.5,
        'MASS 多源协同感知系统 — 风险栅格地图与安全路径规划',
        transform=ax_title.transAxes, ha='center', va='center',
        fontsize=17, fontweight='bold', color='#d0d8ff',
        path_effects=[pe.withStroke(linewidth=2, foreground='#06090f')])

    # ---------- 栅格地图 ----------
    ax = fig.add_subplot(gs[1, 0:3])
    ax.set_facecolor('#0d1117')
    ax.set_title('实时风险栅格地图 (50×50 = 2500 栅格)', fontsize=12, color='#a0b0d0', pad=8)

    blank = np.ones((50, 50, 4)) * 0.15
    blank[:, :, 3] = 0.6
    im = ax.imshow(blank, origin='lower', aspect='equal', extent=[0, 50, 0, 50], interpolation='nearest')

    path_line, = ax.plot([], [], color='#00e5ff', linewidth=2.5, alpha=0.92,
                         label='最优安全路径', zorder=6,
                         path_effects=[pe.withStroke(linewidth=4, foreground='#001a2e')])
    ship_mk, = ax.plot([], [], 'w^', markersize=14, markeredgecolor='#00e5ff',
                       markeredgewidth=1.8, zorder=10, label='本船位置')
    goal_mk, = ax.plot([], [], marker='*', color='#ff4466', markersize=16,
                       markeredgecolor='#ffdd00', markeredgewidth=1, zorder=10, label='目标点')

    ax.set_xlabel('列索引 (东 →)', fontsize=10, color='#8090b0')
    ax.set_ylabel('行索引 (北 →)', fontsize=10, color='#8090b0')
    ax.tick_params(colors='#607090', labelsize=8)
    ax.legend(loc='upper left', fontsize=9, facecolor='#141e2e', edgecolor='#304060',
              labelcolor='#c0d0ff')

    # ---------- 信息面板 ----------
    ax_info = fig.add_subplot(gs[1, 3])
    ax_info.set_facecolor('#121d2e')
    ax_info.axis('off')
    ax_info.set_title('信息面板', fontsize=12, color='#a0b0d0', pad=8)

    legend_data = [
        ('■ 安全  (空闲 > 0.5)', '#22cc55'),
        ('■ 危险  (占用 > 0.5)', '#dd2233'),
        ('■ 未知  (未知 > 0.7)', '#778899'),
        ('■ 警戒  (混合状态)',   '#ccbb22'),
        ('━ 最优安全路径',       '#00e5ff'),
        ('▲ 本船当前位置',       '#ffffff'),
        ('★ 路径目标点',         '#ff4466'),
    ]
    for i, (label, color) in enumerate(legend_data):
        ax_info.text(0.06, 0.96 - i * 0.065, label, transform=ax_info.transAxes,
                     fontsize=9.5, color=color, va='top')

    ax_info.plot([0.04, 0.96], [0.50, 0.50], transform=ax_info.transAxes,
                 color='#304060', linewidth=0.8)

    st = {}
    stat_items = [
        ('safe',    '安全栅格:  --',      0.47, '#22cc55'),
        ('danger',  '危险栅格:  --',      0.41, '#dd4455'),
        ('unknown', '未知栅格:  --',      0.35, '#778899'),
        ('warn',    '警戒栅格:  --',      0.29, '#ccbb22'),
        ('plen',    '路径长度:  --',      0.21, '#00ccdd'),
        ('pcost',   '路径代价:  --',      0.15, '#00ccdd'),
        ('sensor',  '传感器: 等待...',    0.06, '#6688aa'),
    ]
    for key, txt, y, clr in stat_items:
        st[key] = ax_info.text(0.06, y, txt, transform=ax_info.transAxes,
                               fontsize=8.5, color=clr, va='top')

    # ---------- 状态栏 ----------
    ax_bar = fig.add_subplot(gs[2, :])
    ax_bar.set_facecolor('#0d1117')
    ax_bar.axis('off')
    bar_text = ax_bar.text(
        0.01, 0.5,
        '鼠标悬停查看栅格 D-S 概率  |  左键点击设置目标  |  右键清除目标',
        transform=ax_bar.transAxes, fontsize=9.5, color='#607090', va='center')

    # ---------- 鼠标交互 ----------
    def on_move(event):
        if event.inaxes is not ax:
            return
        c, r = int(event.xdata), int(event.ydata)
        if 0 <= r < 50 and 0 <= c < 50:
            with node.lock:
                o = node.bpa_occ[r, c]
                f = node.bpa_free[r, c]
                u = node.bpa_unk[r, c]
                wx = node.origin_x + (c + 0.5) * node.res
                wy = node.origin_y + (r + 0.5) * node.res
            state = '未知' if u > 0.7 else ('危险' if o > 0.5 else ('安全' if f > 0.5 else '警戒'))
            bar_text.set_text(
                f'栅格 [{r}, {c}]  |  世界坐标 ({wx:.1f}, {wy:.1f}) m  |  '
                f'状态: {state}  |  占用: {o:.4f}   空闲: {f:.4f}   未知: {u:.4f}')

    def on_click(event):
        if event.inaxes is not ax:
            return
        c, r = int(event.xdata), int(event.ydata)
        if 0 <= r < 50 and 0 <= c < 50:
            if event.button == 1:
                with node.lock:
                    node.goal = (r, c)
                node._replan()
            elif event.button == 3:
                with node.lock:
                    node.goal = None
                node._replan()

    fig.canvas.mpl_connect('motion_notify_event', on_move)
    fig.canvas.mpl_connect('button_press_event', on_click)

    # ---------- 动画帧 ----------
    def update(_frame):
        with node.lock:
            if not node.data_received:
                return (im,)
            occ = node.bpa_occ.copy()
            fre = node.bpa_free.copy()
            unk = node.bpa_unk.copy()
            vx, vy, vyaw = node.vx, node.vy, node.vyaw
            ox, oy, res = node.origin_x, node.origin_y, node.res
            rows, cols = node.rows, node.cols
            path = list(node.path)
            pcost = node.path_cost
            health = node.sensor_health
            goal = node.goal

        # ---- RGBA 着色 ----
        rgba = np.zeros((rows, cols, 4))

        m_unk = unk > 0.7
        m_dng = (~m_unk) & (occ > 0.5)
        m_saf = (~m_unk) & (~m_dng) & (fre > 0.5)
        m_wrn = (~m_unk) & (~m_dng) & (~m_saf)

        # 灰色 (未知)
        rgba[m_unk] = [0.47, 0.53, 0.60, 0.72]
        # 红色渐变 (危险)
        rgba[m_dng, 0] = 0.35 + 0.65 * np.clip(occ[m_dng], 0, 1)
        rgba[m_dng, 1] = 0.04
        rgba[m_dng, 2] = 0.08
        rgba[m_dng, 3] = 0.92
        # 绿色渐变 (安全)
        rgba[m_saf, 0] = 0.04
        rgba[m_saf, 1] = 0.28 + 0.65 * np.clip(fre[m_saf], 0, 1)
        rgba[m_saf, 2] = 0.12
        rgba[m_saf, 3] = 0.88
        # 黄色 (警戒)
        rgba[m_wrn] = [0.72, 0.68, 0.05, 0.75]

        im.set_data(rgba)
        im.set_extent([0, cols, 0, rows])

        # ---- 路径 ----
        if path:
            path_line.set_data([p[1] + 0.5 for p in path], [p[0] + 0.5 for p in path])
        else:
            path_line.set_data([], [])

        # ---- 船舶 ----
        ship_c = (vx - ox) / res + 0.5
        ship_r = (vy - oy) / res + 0.5
        ship_mk.set_data([ship_c], [ship_r])

        # ---- 目标 ----
        if goal:
            goal_mk.set_data([goal[1] + 0.5], [goal[0] + 0.5])
        elif path:
            goal_mk.set_data([path[-1][1] + 0.5], [path[-1][0] + 0.5])
        else:
            goal_mk.set_data([], [])

        # ---- 坐标轴 ----
        ticks = np.arange(0, cols + 1, 10)
        ax.set_xticks(ticks)
        ax.set_yticks(ticks)
        ax.set_xticklabels([f'{ox + t * res:.0f}' for t in ticks], fontsize=7)
        ax.set_yticklabels([f'{oy + t * res:.0f}' for t in ticks], fontsize=7)
        ax.grid(True, alpha=0.12, color='#405070', linewidth=0.5)

        # ---- 统计 ----
        n_safe = int(m_saf.sum())
        n_dng = int(m_dng.sum())
        n_unk = int(m_unk.sum())
        n_wrn = int(m_wrn.sum())
        st['safe'].set_text(f'安全栅格:  {n_safe}')
        st['danger'].set_text(f'危险栅格:  {n_dng}')
        st['unknown'].set_text(f'未知栅格:  {n_unk}')
        st['warn'].set_text(f'警戒栅格:  {n_wrn}')

        if path:
            st['plen'].set_text(f'路径长度:  {len(path) * res:.1f} m ({len(path)} 步)')
            st['pcost'].set_text(f'路径代价:  {pcost:.1f}')
        else:
            st['plen'].set_text('路径长度:  无可行路径')
            st['pcost'].set_text('路径代价:  ∞')

        # 传感器摘要
        parts = health.split(' | ')
        short = '\n'.join(parts[:3]) if len(parts) >= 3 else health
        if len(short) > 80:
            short = short[:80] + '…'
        st['sensor'].set_text(f'传感器:\n{short}')

        return (im, path_line, ship_mk, goal_mk)

    return fig, update


# ============================================================
# 入口
# ============================================================
def main():
    import signal
    # 忽略SIGINT，防止被其他终端的Ctrl+C干扰
    signal.signal(signal.SIGINT, signal.SIG_IGN)

    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = MASSVisualizer()

    # 使用 matplotlib timer 驱动 rclpy spin，避免 GIL 阻塞
    fig, update_fn = build_ui(node)

    def _spin_some(event=None):
        """在 matplotlib 事件循环中调用 rclpy spin_once"""
        try:
            rclpy.spin_once(node, timeout_sec=0.01)
        except Exception:
            pass

    # 每50ms调用一次spin_once (20Hz)
    spin_timer = fig.canvas.new_timer(interval=50)
    spin_timer.add_callback(_spin_some)
    spin_timer.start()

    _ani = FuncAnimation(fig, update_fn, interval=500, blit=False, cache_frame_data=False)

    try:
        plt.show()
    except Exception:
        pass

    spin_timer.stop()

    try:
        node.destroy_node()
    except Exception:
        pass
    try:
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == '__main__':
    main()
