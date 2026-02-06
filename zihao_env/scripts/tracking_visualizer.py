#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX 目标跟踪可视化面板
======================
实时显示目标跟踪状态、轨迹和风险

功能:
1. 2D鸟瞰图显示船和目标
2. 实时轨迹绘制
3. 风险区域可视化
4. 跟踪统计信息

启动:
    cd ~/vrx_ws && source install/setup.bash
    python3 ~/vrx_ws/zihao_env/scripts/tracking_visualizer.py
"""

import sys
import json
import math
import threading
from collections import deque
from datetime import datetime

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# GUI
try:
    import tkinter as tk
    from tkinter import ttk
    HAS_TK = True
except ImportError:
    HAS_TK = False
    print("Error: tkinter not available")
    sys.exit(1)


class TrackingVisualizer(Node):
    """目标跟踪可视化节点"""
    
    def __init__(self):
        super().__init__('tracking_visualizer')
        
        # 数据存储
        self.boat_pose = {'x': 0, 'y': 0, 'yaw': 0}
        self.tracks = {}  # track_id -> track_data
        self.gt_targets = {}  # target_id -> target_data
        self.trajectories = {}  # track_id -> deque of (x, y)
        self.max_trajectory_len = 100
        
        # 统计
        self.stats = {
            'num_tracks': 0,
            'num_gt': 0,
            'avg_error': 0,
            'max_risk': 0,
            'fps': 0
        }
        self.last_update = datetime.now()
        self.update_count = 0
        
        # 订阅话题
        self.gt_sub = self.create_subscription(
            String, '/gt/targets', self.gt_callback, 10)
        self.track_sub = self.create_subscription(
            String, '/tracker/targets', self.track_callback, 10)
        self.risk_sub = self.create_subscription(
            String, '/uncertainty/targets', self.risk_callback, 10)
        
        self.get_logger().info('Tracking Visualizer initialized')
    
    def gt_callback(self, msg):
        """处理GT数据"""
        try:
            data = json.loads(msg.data)
            
            # 更新船体位置
            wamv = data.get('wamv', {})
            self.boat_pose = {
                'x': wamv.get('x', 0),
                'y': wamv.get('y', 0),
                'yaw': wamv.get('yaw', 0)
            }
            
            # 更新GT目标
            self.gt_targets = {}
            for t in data.get('targets', []):
                tid = t.get('id', '')
                world = t.get('world', {})
                self.gt_targets[tid] = {
                    'x': world.get('x', 0),
                    'y': world.get('y', 0),
                    'type': t.get('type', 'unknown'),
                    'range': t.get('range', 0),
                    'bearing': t.get('bearing_deg', 0),
                    'visible': t.get('visible', True)
                }
            
            self.stats['num_gt'] = len(self.gt_targets)
            self._update_fps()
            
        except Exception as e:
            self.get_logger().warn(f'GT callback error: {e}')
    
    def track_callback(self, msg):
        """处理跟踪数据"""
        try:
            data = json.loads(msg.data)
            
            self.tracks = {}
            for t in data.get('tracks', []):
                tid = t.get('track_id', '')
                pos = t.get('position', {})
                vel = t.get('velocity', {})
                
                self.tracks[tid] = {
                    'x': pos.get('x', 0),
                    'y': pos.get('y', 0),
                    'vx': vel.get('vx', 0),
                    'vy': vel.get('vy', 0),
                    'speed': t.get('speed', 0),
                    'type': t.get('target_type', 'unknown'),
                    'age': t.get('age', 0),
                    'hits': t.get('hits', 0)
                }
                
                # 更新轨迹
                if tid not in self.trajectories:
                    self.trajectories[tid] = deque(maxlen=self.max_trajectory_len)
                self.trajectories[tid].append((pos.get('x', 0), pos.get('y', 0)))
            
            self.stats['num_tracks'] = len(self.tracks)
            
        except Exception as e:
            self.get_logger().warn(f'Track callback error: {e}')
    
    def risk_callback(self, msg):
        """处理风险数据"""
        try:
            data = json.loads(msg.data)
            summary = data.get('summary', {})
            self.stats['max_risk'] = summary.get('max_risk', 0)
            self.stats['avg_error'] = summary.get('avg_uncertainty', 0)
        except:
            pass
    
    def _update_fps(self):
        """更新FPS统计"""
        self.update_count += 1
        now = datetime.now()
        elapsed = (now - self.last_update).total_seconds()
        if elapsed >= 1.0:
            self.stats['fps'] = self.update_count / elapsed
            self.update_count = 0
            self.last_update = now


class VisualizerGUI:
    """可视化GUI"""
    
    def __init__(self, node: TrackingVisualizer):
        self.node = node
        
        # 创建窗口
        self.root = tk.Tk()
        self.root.title("🚢 VRX 目标跟踪可视化")
        self.root.geometry("1200x800")
        self.root.configure(bg='#1e1e1e')
        
        # 视图参数
        self.view_center = [-450, 170]  # 默认中心点
        self.view_scale = 2.0  # 像素/米
        self.canvas_size = (800, 600)
        
        self._create_widgets()
        
        # 更新定时器
        self.update_interval = 100  # ms
        self.root.after(self.update_interval, self._update)
    
    def _create_widgets(self):
        """创建界面组件"""
        # 主框架
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)
        
        # 左侧: 画布
        left_frame = ttk.Frame(main_frame)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        
        # 画布标题
        title_label = ttk.Label(left_frame, text="🗺️ 目标跟踪视图", 
                                font=('Arial', 14, 'bold'))
        title_label.pack(pady=5)
        
        # 画布
        self.canvas = tk.Canvas(left_frame, 
                                width=self.canvas_size[0], 
                                height=self.canvas_size[1],
                                bg='#0a192f',  # 深蓝色背景
                                highlightthickness=2,
                                highlightbackground='#64ffda')
        self.canvas.pack(padx=5, pady=5)
        
        # 画布事件
        self.canvas.bind('<MouseWheel>', self._on_scroll)
        self.canvas.bind('<Button-4>', self._on_scroll)
        self.canvas.bind('<Button-5>', self._on_scroll)
        self.canvas.bind('<B1-Motion>', self._on_drag)
        self.canvas.bind('<Button-1>', self._on_click)
        self.last_mouse_pos = None
        
        # 控制按钮
        ctrl_frame = ttk.Frame(left_frame)
        ctrl_frame.pack(fill=tk.X, pady=5)
        
        ttk.Button(ctrl_frame, text="🔍 放大", 
                   command=lambda: self._zoom(1.2)).pack(side=tk.LEFT, padx=2)
        ttk.Button(ctrl_frame, text="🔍 缩小", 
                   command=lambda: self._zoom(0.8)).pack(side=tk.LEFT, padx=2)
        ttk.Button(ctrl_frame, text="🎯 居中船", 
                   command=self._center_on_boat).pack(side=tk.LEFT, padx=2)
        ttk.Button(ctrl_frame, text="🎯 居中目标", 
                   command=self._center_on_targets).pack(side=tk.LEFT, padx=2)
        
        # 右侧: 信息面板
        right_frame = ttk.Frame(main_frame, width=350)
        right_frame.pack(side=tk.RIGHT, fill=tk.Y, padx=10)
        right_frame.pack_propagate(False)
        
        # 统计信息
        stats_frame = ttk.LabelFrame(right_frame, text="📊 统计信息")
        stats_frame.pack(fill=tk.X, pady=5)
        
        self.stats_labels = {}
        stats_items = [
            ('num_tracks', '跟踪目标数'),
            ('num_gt', 'GT目标数'),
            ('max_risk', '最大风险'),
            ('avg_error', '平均不确定性'),
            ('fps', '更新频率')
        ]
        for key, name in stats_items:
            frame = ttk.Frame(stats_frame)
            frame.pack(fill=tk.X, padx=5, pady=2)
            ttk.Label(frame, text=f"{name}:", width=15).pack(side=tk.LEFT)
            label = ttk.Label(frame, text="--", width=10)
            label.pack(side=tk.RIGHT)
            self.stats_labels[key] = label
        
        # 船体信息
        boat_frame = ttk.LabelFrame(right_frame, text="🚢 船体状态")
        boat_frame.pack(fill=tk.X, pady=5)
        
        self.boat_labels = {}
        boat_items = [('x', 'X位置 (m)'), ('y', 'Y位置 (m)'), ('yaw', '航向 (°)')]
        for key, name in boat_items:
            frame = ttk.Frame(boat_frame)
            frame.pack(fill=tk.X, padx=5, pady=2)
            ttk.Label(frame, text=f"{name}:", width=15).pack(side=tk.LEFT)
            label = ttk.Label(frame, text="--", width=10)
            label.pack(side=tk.RIGHT)
            self.boat_labels[key] = label
        
        # 目标列表
        targets_frame = ttk.LabelFrame(right_frame, text="🎯 跟踪目标")
        targets_frame.pack(fill=tk.BOTH, expand=True, pady=5)
        
        # 目标表格
        columns = ('ID', '类型', '距离', '速度')
        self.target_tree = ttk.Treeview(targets_frame, columns=columns, 
                                         show='headings', height=10)
        for col in columns:
            self.target_tree.heading(col, text=col)
            self.target_tree.column(col, width=70)
        self.target_tree.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)
        
        # 图例
        legend_frame = ttk.LabelFrame(right_frame, text="📝 图例")
        legend_frame.pack(fill=tk.X, pady=5)
        
        legends = [
            ('🟢', 'GT目标'),
            ('🔵', '跟踪目标'),
            ('🟡', '船体位置'),
            ('🔴', '高风险区'),
            ('━━', '预测轨迹')
        ]
        for symbol, desc in legends:
            frame = ttk.Frame(legend_frame)
            frame.pack(fill=tk.X, padx=5, pady=1)
            ttk.Label(frame, text=symbol, width=3).pack(side=tk.LEFT)
            ttk.Label(frame, text=desc).pack(side=tk.LEFT)
    
    def _world_to_canvas(self, x, y):
        """世界坐标转画布坐标"""
        cx = self.canvas_size[0] / 2 + (x - self.view_center[0]) * self.view_scale
        cy = self.canvas_size[1] / 2 - (y - self.view_center[1]) * self.view_scale
        return cx, cy
    
    def _zoom(self, factor):
        """缩放"""
        self.view_scale *= factor
        self.view_scale = max(0.1, min(10.0, self.view_scale))
    
    def _center_on_boat(self):
        """居中到船"""
        self.view_center = [self.node.boat_pose['x'], self.node.boat_pose['y']]
    
    def _center_on_targets(self):
        """居中到目标"""
        if self.node.gt_targets:
            xs = [t['x'] for t in self.node.gt_targets.values()]
            ys = [t['y'] for t in self.node.gt_targets.values()]
            self.view_center = [sum(xs)/len(xs), sum(ys)/len(ys)]
    
    def _on_scroll(self, event):
        """滚轮缩放"""
        if event.num == 4 or event.delta > 0:
            self._zoom(1.1)
        else:
            self._zoom(0.9)
    
    def _on_click(self, event):
        """点击记录位置"""
        self.last_mouse_pos = (event.x, event.y)
    
    def _on_drag(self, event):
        """拖动平移"""
        if self.last_mouse_pos:
            dx = (event.x - self.last_mouse_pos[0]) / self.view_scale
            dy = -(event.y - self.last_mouse_pos[1]) / self.view_scale
            self.view_center[0] -= dx
            self.view_center[1] -= dy
        self.last_mouse_pos = (event.x, event.y)
    
    def _draw_grid(self):
        """绘制网格"""
        # 计算网格间距
        grid_size = 50  # 米
        
        # 计算可见范围
        w, h = self.canvas_size
        x_min = self.view_center[0] - w / (2 * self.view_scale)
        x_max = self.view_center[0] + w / (2 * self.view_scale)
        y_min = self.view_center[1] - h / (2 * self.view_scale)
        y_max = self.view_center[1] + h / (2 * self.view_scale)
        
        # 绘制垂直线
        x = int(x_min / grid_size) * grid_size
        while x < x_max:
            cx, _ = self._world_to_canvas(x, 0)
            self.canvas.create_line(cx, 0, cx, h, fill='#1a3a5c', dash=(2, 4))
            x += grid_size
        
        # 绘制水平线
        y = int(y_min / grid_size) * grid_size
        while y < y_max:
            _, cy = self._world_to_canvas(0, y)
            self.canvas.create_line(0, cy, w, cy, fill='#1a3a5c', dash=(2, 4))
            y += grid_size
    
    def _draw_boat(self):
        """绘制船"""
        x, y = self._world_to_canvas(self.node.boat_pose['x'], self.node.boat_pose['y'])
        yaw = self.node.boat_pose['yaw']
        
        # 船体形状 (三角形)
        size = 15
        points = []
        for angle in [0, 140, 180, 220]:
            rad = math.radians(angle + math.degrees(yaw))
            r = size if angle == 0 else size * 0.6
            px = x + r * math.cos(rad)
            py = y - r * math.sin(rad)
            points.extend([px, py])
        
        self.canvas.create_polygon(points, fill='#ffd700', outline='#fff', width=2)
        
        # 船头方向
        rad = yaw
        self.canvas.create_line(
            x, y,
            x + 25 * math.cos(rad), y - 25 * math.sin(rad),
            fill='#ffd700', width=2, arrow=tk.LAST
        )
    
    def _draw_gt_targets(self):
        """绘制GT目标"""
        for tid, target in self.node.gt_targets.items():
            x, y = self._world_to_canvas(target['x'], target['y'])
            
            # 根据类型选择颜色
            if 'boat' in target['type']:
                color = '#ff6b6b'  # 红色 - 船
            elif 'buoy' in target['type']:
                color = '#4ecdc4'  # 青色 - 浮标
            else:
                color = '#95e1d3'  # 绿色 - 其他
            
            # 绘制目标
            r = 8
            self.canvas.create_oval(x-r, y-r, x+r, y+r, 
                                   fill=color, outline='#fff', width=1)
            
            # 标签
            self.canvas.create_text(x, y-15, text=tid.split('_')[-1], 
                                   fill='#fff', font=('Arial', 8))
    
    def _draw_tracks(self):
        """绘制跟踪目标和轨迹"""
        for tid, track in self.node.tracks.items():
            x, y = self._world_to_canvas(track['x'], track['y'])
            
            # 绘制轨迹
            if tid in self.node.trajectories and len(self.node.trajectories[tid]) > 1:
                points = []
                for wx, wy in self.node.trajectories[tid]:
                    cx, cy = self._world_to_canvas(wx, wy)
                    points.extend([cx, cy])
                if len(points) >= 4:
                    self.canvas.create_line(points, fill='#64b5f6', width=2, smooth=True)
            
            # 绘制跟踪点
            r = 6
            self.canvas.create_oval(x-r, y-r, x+r, y+r,
                                   fill='#2196f3', outline='#fff', width=2)
            
            # 速度向量
            if track['speed'] > 0.5:
                vx = track['vx'] * 5  # 缩放
                vy = track['vy'] * 5
                self.canvas.create_line(
                    x, y,
                    x + vx * self.view_scale, y - vy * self.view_scale,
                    fill='#ff9800', width=2, arrow=tk.LAST
                )
    
    def _draw_risk_zones(self):
        """绘制风险区域"""
        for tid, target in self.node.gt_targets.items():
            x, y = self._world_to_canvas(target['x'], target['y'])
            
            # 碰撞风险区 (5m)
            r1 = 5 * self.view_scale
            self.canvas.create_oval(x-r1, y-r1, x+r1, y+r1,
                                   fill='', outline='#ff5252', width=1, dash=(3, 3))
            
            # 警告区 (15m)
            r2 = 15 * self.view_scale
            self.canvas.create_oval(x-r2, y-r2, x+r2, y+r2,
                                   fill='', outline='#ffab40', width=1, dash=(5, 5))
    
    def _update_canvas(self):
        """更新画布"""
        self.canvas.delete('all')
        
        # 绘制各层
        self._draw_grid()
        self._draw_risk_zones()
        self._draw_gt_targets()
        self._draw_tracks()
        self._draw_boat()
        
        # 比例尺
        scale_len = 50  # 米
        scale_px = scale_len * self.view_scale
        self.canvas.create_line(20, self.canvas_size[1]-20, 
                               20+scale_px, self.canvas_size[1]-20,
                               fill='#fff', width=2)
        self.canvas.create_text(20+scale_px/2, self.canvas_size[1]-30,
                               text=f'{scale_len}m', fill='#fff', font=('Arial', 10))
    
    def _update_info(self):
        """更新信息面板"""
        # 统计
        for key, label in self.stats_labels.items():
            val = self.node.stats.get(key, 0)
            if key in ['max_risk', 'avg_error']:
                label.config(text=f'{val:.3f}')
            elif key == 'fps':
                label.config(text=f'{val:.1f} Hz')
            else:
                label.config(text=str(val))
        
        # 船体
        self.boat_labels['x'].config(text=f'{self.node.boat_pose["x"]:.1f}')
        self.boat_labels['y'].config(text=f'{self.node.boat_pose["y"]:.1f}')
        self.boat_labels['yaw'].config(text=f'{math.degrees(self.node.boat_pose["yaw"]):.1f}')
        
        # 目标列表
        self.target_tree.delete(*self.target_tree.get_children())
        for tid, track in self.node.tracks.items():
            # 计算距离
            dx = track['x'] - self.node.boat_pose['x']
            dy = track['y'] - self.node.boat_pose['y']
            dist = math.sqrt(dx*dx + dy*dy)
            
            self.target_tree.insert('', 'end', values=(
                tid.split('_')[-1],
                track['type'][:8],
                f'{dist:.1f}m',
                f'{track["speed"]:.1f}m/s'
            ))
    
    def _update(self):
        """定时更新"""
        try:
            # ROS spin
            rclpy.spin_once(self.node, timeout_sec=0.01)
            
            # 更新显示
            self._update_canvas()
            self._update_info()
            
        except Exception as e:
            print(f'Update error: {e}')
        
        # 下次更新
        self.root.after(self.update_interval, self._update)
    
    def run(self):
        """运行GUI"""
        self.root.mainloop()


def main():
    rclpy.init()
    node = TrackingVisualizer()
    
    print("\n🎯 VRX 目标跟踪可视化")
    print("   操作: 滚轮缩放, 拖动平移")
    print("   订阅: /gt/targets, /tracker/targets\n")
    
    gui = VisualizerGUI(node)
    
    try:
        gui.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
