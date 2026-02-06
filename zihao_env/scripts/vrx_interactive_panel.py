#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX 交互式控制面板
可视化 + 完整控制功能
"""

import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext
import subprocess
import threading
import json
import os
import signal
import time
import math
import random
from datetime import datetime
from pathlib import Path

# 检查ROS2
try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    HAS_ROS = True
except ImportError:
    HAS_ROS = False
    print("警告: ROS2未加载，部分功能受限")


class VRXInteractivePanel:
    def __init__(self, root):
        self.root = root
        self.root.title("🚢 VRX 多传感器融合验证平台 - 交互式控制面板")
        self.root.geometry("1400x900")
        self.root.configure(bg='#0a0a1a')
        
        # 路径配置
        self.base_path = Path(os.path.expanduser("~/vrx_ws/zihao_env"))
        self.scripts_path = self.base_path / "scripts"
        
        # 进程管理
        self.processes = {}
        self.running = True
        
        # 环境参数
        self.params = {
            'num_targets': tk.IntVar(value=5),
            'noise_level': tk.DoubleVar(value=0.1),
            'update_rate': tk.DoubleVar(value=10.0),
            'detection_range': tk.DoubleVar(value=500.0),
            'target_speed': tk.DoubleVar(value=2.0),
        }
        
        # 可视化数据
        self.targets = {}  # 真值目标
        self.tracks = {}   # 跟踪结果
        self.boat_pos = (0, 0, 0)  # 船位置
        self.trajectory_history = {}  # 轨迹历史
        
        # 视图参数
        self.view_scale = 1.0
        self.view_offset = [0, 0]
        self.drag_start = None
        
        # 模块状态
        self.module_status = {
            'spawn': False,
            'gt_pub': False,
            'tracker': False,
        }
        
        # 创建界面
        self.setup_styles()
        self.create_layout()
        
        # 启动数据更新
        self.start_data_update()
        
        # 绑定关闭
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)
    
    def setup_styles(self):
        style = ttk.Style()
        style.theme_use('clam')
        
        style.configure('Dark.TFrame', background='#0a0a1a')
        style.configure('Card.TFrame', background='#1a1a2e')
        style.configure('Title.TLabel', font=('Arial', 14, 'bold'), 
                       background='#0a0a1a', foreground='#00fff5')
        style.configure('Header.TLabel', font=('Arial', 11, 'bold'), 
                       background='#1a1a2e', foreground='#00fff5')
        style.configure('Info.TLabel', font=('Consolas', 10), 
                       background='#1a1a2e', foreground='#ffffff')
        style.configure('Status.TLabel', font=('Consolas', 9), 
                       background='#0f3460', foreground='#00ff00')
        style.configure('Running.TLabel', font=('Arial', 10, 'bold'),
                       background='#1a1a2e', foreground='#00ff00')
        style.configure('Stopped.TLabel', font=('Arial', 10, 'bold'),
                       background='#1a1a2e', foreground='#ff4444')
        
        style.configure('Start.TButton', font=('Arial', 10, 'bold'))
        style.configure('Stop.TButton', font=('Arial', 10, 'bold'))
        style.configure('Card.TLabelframe', background='#1a1a2e')
        style.configure('Card.TLabelframe.Label', background='#1a1a2e', 
                       foreground='#00fff5', font=('Arial', 10, 'bold'))
    
    def create_layout(self):
        # 顶部标题
        header = ttk.Frame(self.root, style='Dark.TFrame')
        header.pack(fill='x', padx=10, pady=5)
        
        ttk.Label(header, text="🚢 VRX 多传感器融合验证平台", 
                 style='Title.TLabel').pack(side='left')
        
        self.status_label = ttk.Label(header, text="● 就绪", style='Status.TLabel')
        self.status_label.pack(side='right', padx=10)
        
        # 主内容区 - 三栏布局
        main = ttk.Frame(self.root, style='Dark.TFrame')
        main.pack(fill='both', expand=True, padx=10, pady=5)
        
        # 左栏：控制面板
        left = ttk.Frame(main, style='Dark.TFrame', width=300)
        left.pack(side='left', fill='y', padx=5)
        left.pack_propagate(False)
        
        self.create_control_panel(left)
        
        # 中间：可视化区域
        center = ttk.Frame(main, style='Dark.TFrame')
        center.pack(side='left', fill='both', expand=True, padx=5)
        
        self.create_visualization(center)
        
        # 右栏：状态和日志
        right = ttk.Frame(main, style='Dark.TFrame', width=300)
        right.pack(side='right', fill='y', padx=5)
        right.pack_propagate(False)
        
        self.create_status_panel(right)
    
    def create_control_panel(self, parent):
        """左侧控制面板"""
        
        # === 模块控制 ===
        module_frame = ttk.LabelFrame(parent, text="🎮 模块控制", 
                                     style='Card.TLabelframe', padding=10)
        module_frame.pack(fill='x', pady=5)
        
        # 目标生成器
        row1 = ttk.Frame(module_frame, style='Card.TFrame')
        row1.pack(fill='x', pady=3)
        ttk.Label(row1, text="🎯 目标生成", style='Info.TLabel', width=12).pack(side='left')
        self.spawn_status = ttk.Label(row1, text="● 停止", style='Stopped.TLabel')
        self.spawn_status.pack(side='left', padx=5)
        ttk.Button(row1, text="▶", width=3, 
                  command=self.start_spawn).pack(side='right', padx=2)
        ttk.Button(row1, text="■", width=3,
                  command=self.stop_spawn).pack(side='right', padx=2)
        
        # 真值发布
        row2 = ttk.Frame(module_frame, style='Card.TFrame')
        row2.pack(fill='x', pady=3)
        ttk.Label(row2, text="📡 真值发布", style='Info.TLabel', width=12).pack(side='left')
        self.gt_status = ttk.Label(row2, text="● 停止", style='Stopped.TLabel')
        self.gt_status.pack(side='left', padx=5)
        ttk.Button(row2, text="▶", width=3,
                  command=self.start_gt_publisher).pack(side='right', padx=2)
        ttk.Button(row2, text="■", width=3,
                  command=self.stop_gt_publisher).pack(side='right', padx=2)
        
        # 目标跟踪
        row3 = ttk.Frame(module_frame, style='Card.TFrame')
        row3.pack(fill='x', pady=3)
        ttk.Label(row3, text="🔍 目标跟踪", style='Info.TLabel', width=12).pack(side='left')
        self.tracker_status = ttk.Label(row3, text="● 停止", style='Stopped.TLabel')
        self.tracker_status.pack(side='left', padx=5)
        ttk.Button(row3, text="▶", width=3,
                  command=self.start_tracker).pack(side='right', padx=2)
        ttk.Button(row3, text="■", width=3,
                  command=self.stop_tracker).pack(side='right', padx=2)
        
        # 快捷按钮
        quick_frame = ttk.Frame(module_frame, style='Card.TFrame')
        quick_frame.pack(fill='x', pady=10)
        
        ttk.Button(quick_frame, text="🚀 全部启动", 
                  command=self.start_all,
                  style='Start.TButton').pack(fill='x', pady=2)
        ttk.Button(quick_frame, text="⏹️ 全部停止",
                  command=self.stop_all,
                  style='Stop.TButton').pack(fill='x', pady=2)
        
        # === 环境参数 ===
        param_frame = ttk.LabelFrame(parent, text="⚙️ 环境参数",
                                    style='Card.TLabelframe', padding=10)
        param_frame.pack(fill='x', pady=5)
        
        # 目标数量
        self.create_param_slider(param_frame, "目标数量", self.params['num_targets'], 
                                1, 20, 1, self.on_targets_change)
        
        # 噪声等级
        self.create_param_slider(param_frame, "噪声等级", self.params['noise_level'],
                                0, 1, 0.1, self.on_noise_change)
        
        # 目标速度
        self.create_param_slider(param_frame, "目标速度", self.params['target_speed'],
                                0.5, 10, 0.5, self.on_speed_change)
        
        # 检测范围
        self.create_param_slider(param_frame, "检测范围", self.params['detection_range'],
                                100, 1000, 50, self.on_range_change)
        
        # 应用按钮
        ttk.Button(param_frame, text="🔄 应用参数并重启",
                  command=self.apply_params).pack(fill='x', pady=5)
        
        # === 场景选择 ===
        scene_frame = ttk.LabelFrame(parent, text="🌊 场景选择",
                                    style='Card.TLabelframe', padding=10)
        scene_frame.pack(fill='x', pady=5)
        
        self.scene_var = tk.StringVar(value="harbor")
        scenes = [("🏖️ 港口场景", "harbor"), 
                  ("🌊 开阔海域", "open_sea"),
                  ("⛈️ 恶劣天气", "storm"),
                  ("🌙 夜间场景", "night")]
        
        for text, value in scenes:
            ttk.Radiobutton(scene_frame, text=text, value=value,
                           variable=self.scene_var,
                           command=self.on_scene_change).pack(anchor='w', pady=2)
        
        # === 手动添加目标 ===
        add_frame = ttk.LabelFrame(parent, text="➕ 手动添加目标",
                                  style='Card.TLabelframe', padding=10)
        add_frame.pack(fill='x', pady=5)
        
        coord_frame = ttk.Frame(add_frame, style='Card.TFrame')
        coord_frame.pack(fill='x')
        
        ttk.Label(coord_frame, text="X:", style='Info.TLabel').pack(side='left')
        self.manual_x = ttk.Entry(coord_frame, width=8)
        self.manual_x.pack(side='left', padx=2)
        self.manual_x.insert(0, "100")
        
        ttk.Label(coord_frame, text="Y:", style='Info.TLabel').pack(side='left')
        self.manual_y = ttk.Entry(coord_frame, width=8)
        self.manual_y.pack(side='left', padx=2)
        self.manual_y.insert(0, "100")
        
        type_frame = ttk.Frame(add_frame, style='Card.TFrame')
        type_frame.pack(fill='x', pady=5)
        
        ttk.Label(type_frame, text="类型:", style='Info.TLabel').pack(side='left')
        self.target_type = ttk.Combobox(type_frame, values=['boat', 'buoy', 'debris'], width=10)
        self.target_type.set('boat')
        self.target_type.pack(side='left', padx=5)
        
        ttk.Button(add_frame, text="添加目标",
                  command=self.add_manual_target).pack(fill='x', pady=2)
    
    def create_param_slider(self, parent, label, var, min_val, max_val, step, callback):
        """创建参数滑块"""
        frame = ttk.Frame(parent, style='Card.TFrame')
        frame.pack(fill='x', pady=3)
        
        ttk.Label(frame, text=f"{label}:", style='Info.TLabel', width=10).pack(side='left')
        
        value_label = ttk.Label(frame, text=str(var.get()), style='Info.TLabel', width=6)
        value_label.pack(side='right')
        
        if isinstance(var.get(), int):
            slider = ttk.Scale(frame, from_=min_val, to=max_val, variable=var,
                              command=lambda v: [var.set(int(float(v))), 
                                                value_label.config(text=str(int(float(v)))),
                                                callback()])
        else:
            slider = ttk.Scale(frame, from_=min_val, to=max_val, variable=var,
                              command=lambda v: [value_label.config(text=f"{float(v):.1f}"),
                                                callback()])
        slider.pack(side='left', fill='x', expand=True, padx=5)
    
    def create_visualization(self, parent):
        """中间可视化区域"""
        viz_frame = ttk.LabelFrame(parent, text="📍 实时跟踪可视化",
                                  style='Card.TLabelframe', padding=5)
        viz_frame.pack(fill='both', expand=True)
        
        # 画布
        self.canvas = tk.Canvas(viz_frame, bg='#0a1628', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)
        
        # 绑定事件
        self.canvas.bind('<MouseWheel>', self.on_mouse_wheel)
        self.canvas.bind('<Button-4>', lambda e: self.on_mouse_wheel_linux(e, 1))
        self.canvas.bind('<Button-5>', lambda e: self.on_mouse_wheel_linux(e, -1))
        self.canvas.bind('<ButtonPress-1>', self.on_drag_start)
        self.canvas.bind('<B1-Motion>', self.on_drag)
        self.canvas.bind('<ButtonRelease-1>', self.on_drag_end)
        self.canvas.bind('<Double-Button-1>', self.on_double_click)
        self.canvas.bind('<Configure>', self.on_canvas_resize)
        
        # 工具栏
        toolbar = ttk.Frame(viz_frame, style='Card.TFrame')
        toolbar.pack(fill='x', pady=5)
        
        ttk.Button(toolbar, text="🔍+", width=4,
                  command=lambda: self.zoom(1.2)).pack(side='left', padx=2)
        ttk.Button(toolbar, text="🔍-", width=4,
                  command=lambda: self.zoom(0.8)).pack(side='left', padx=2)
        ttk.Button(toolbar, text="🏠 重置视图", 
                  command=self.reset_view).pack(side='left', padx=5)
        ttk.Button(toolbar, text="📸 截图",
                  command=self.take_screenshot).pack(side='left', padx=2)
        
        # 图例
        legend_frame = ttk.Frame(toolbar, style='Card.TFrame')
        legend_frame.pack(side='right')
        
        legends = [("⚪ 真值", "#ffffff"), ("🔵 跟踪", "#00aaff"), 
                   ("🟢 船只", "#00ff00"), ("🔴 障碍", "#ff4444")]
        for text, color in legends:
            ttk.Label(legend_frame, text=text, style='Info.TLabel').pack(side='left', padx=5)
    
    def create_status_panel(self, parent):
        """右侧状态面板"""
        
        # === 统计信息 ===
        stats_frame = ttk.LabelFrame(parent, text="📊 统计信息",
                                    style='Card.TLabelframe', padding=10)
        stats_frame.pack(fill='x', pady=5)
        
        self.stats_labels = {}
        stats = [
            ('targets', '🎯 目标数量', '0'),
            ('tracks', '📍 跟踪数量', '0'),
            ('fps', '⏱️ 更新频率', '0 Hz'),
            ('error', '📏 平均误差', '0.0 m'),
        ]
        
        for key, label, default in stats:
            row = ttk.Frame(stats_frame, style='Card.TFrame')
            row.pack(fill='x', pady=2)
            ttk.Label(row, text=label, style='Info.TLabel').pack(side='left')
            self.stats_labels[key] = ttk.Label(row, text=default, style='Info.TLabel')
            self.stats_labels[key].pack(side='right')
        
        # === 目标列表 ===
        list_frame = ttk.LabelFrame(parent, text="📋 目标列表",
                                   style='Card.TLabelframe', padding=10)
        list_frame.pack(fill='both', expand=True, pady=5)
        
        # 表格
        columns = ('ID', '类型', '位置', '状态')
        self.target_tree = ttk.Treeview(list_frame, columns=columns, show='headings', height=8)
        
        for col in columns:
            self.target_tree.heading(col, text=col)
            self.target_tree.column(col, width=60)
        
        self.target_tree.pack(fill='both', expand=True)
        
        # 目标操作按钮
        btn_frame = ttk.Frame(list_frame, style='Card.TFrame')
        btn_frame.pack(fill='x', pady=5)
        
        ttk.Button(btn_frame, text="删除选中",
                  command=self.delete_selected_target).pack(side='left', padx=2)
        ttk.Button(btn_frame, text="清空所有",
                  command=self.clear_all_targets).pack(side='left', padx=2)
        
        # === 日志 ===
        log_frame = ttk.LabelFrame(parent, text="📜 运行日志",
                                  style='Card.TLabelframe', padding=5)
        log_frame.pack(fill='both', expand=True, pady=5)
        
        self.log_text = scrolledtext.ScrolledText(log_frame, height=10,
                                                  bg='#0f0f23', fg='#00ff00',
                                                  font=('Consolas', 8))
        self.log_text.pack(fill='both', expand=True)
    
    # ========== 模块控制 ==========
    
    def start_spawn(self):
        """启动目标生成器"""
        num = self.params['num_targets'].get()
        seed = int(time.time())
        
        cmd = f"source ~/vrx_ws/install/setup.bash && python3 {self.scripts_path}/spawn_targets.py --num {num} --seed {seed}"
        
        self.processes['spawn'] = subprocess.Popen(
            cmd, shell=True, executable='/bin/bash',
            stdout=subprocess.PIPE, stderr=subprocess.PIPE
        )
        
        self.module_status['spawn'] = True
        self.spawn_status.config(text="● 运行中", style='Running.TLabel')
        self.log(f"启动目标生成器: {num}个目标")
    
    def stop_spawn(self):
        """停止目标生成器"""
        if 'spawn' in self.processes:
            try:
                self.processes['spawn'].terminate()
            except:
                pass
        subprocess.run("pkill -f spawn_targets", shell=True, stderr=subprocess.DEVNULL)
        
        self.module_status['spawn'] = False
        self.spawn_status.config(text="● 停止", style='Stopped.TLabel')
        self.log("停止目标生成器")
    
    def start_gt_publisher(self):
        """启动真值发布器"""
        cmd = f"source ~/vrx_ws/install/setup.bash && python3 {self.scripts_path}/gt_publisher.py"
        
        self.processes['gt_pub'] = subprocess.Popen(
            cmd, shell=True, executable='/bin/bash',
            stdout=subprocess.PIPE, stderr=subprocess.PIPE
        )
        
        self.module_status['gt_pub'] = True
        self.gt_status.config(text="● 运行中", style='Running.TLabel')
        self.log("启动真值发布器")
    
    def stop_gt_publisher(self):
        """停止真值发布器"""
        if 'gt_pub' in self.processes:
            try:
                self.processes['gt_pub'].terminate()
            except:
                pass
        subprocess.run("pkill -f gt_publisher", shell=True, stderr=subprocess.DEVNULL)
        
        self.module_status['gt_pub'] = False
        self.gt_status.config(text="● 停止", style='Stopped.TLabel')
        self.log("停止真值发布器")
    
    def start_tracker(self):
        """启动目标跟踪器"""
        cmd = f"source ~/vrx_ws/install/setup.bash && python3 {self.scripts_path}/target_tracker.py"
        
        self.processes['tracker'] = subprocess.Popen(
            cmd, shell=True, executable='/bin/bash',
            stdout=subprocess.PIPE, stderr=subprocess.PIPE
        )
        
        self.module_status['tracker'] = True
        self.tracker_status.config(text="● 运行中", style='Running.TLabel')
        self.log("启动目标跟踪器")
    
    def stop_tracker(self):
        """停止目标跟踪器"""
        if 'tracker' in self.processes:
            try:
                self.processes['tracker'].terminate()
            except:
                pass
        subprocess.run("pkill -f target_tracker", shell=True, stderr=subprocess.DEVNULL)
        
        self.module_status['tracker'] = False
        self.tracker_status.config(text="● 停止", style='Stopped.TLabel')
        self.log("停止目标跟踪器")
    
    def start_all(self):
        """启动所有模块"""
        self.log("🚀 启动所有模块...")
        self.start_spawn()
        self.root.after(2000, self.start_gt_publisher)
        self.root.after(4000, self.start_tracker)
        self.root.after(5000, lambda: self.log("✅ 所有模块已启动"))
    
    def stop_all(self):
        """停止所有模块"""
        self.log("⏹️ 停止所有模块...")
        self.stop_tracker()
        self.stop_gt_publisher()
        self.stop_spawn()
        self.targets.clear()
        self.tracks.clear()
        self.log("✅ 所有模块已停止")
    
    # ========== 参数控制 ==========
    
    def on_targets_change(self):
        self.log(f"目标数量设置为: {self.params['num_targets'].get()}")
    
    def on_noise_change(self):
        self.log(f"噪声等级设置为: {self.params['noise_level'].get():.1f}")
    
    def on_speed_change(self):
        self.log(f"目标速度设置为: {self.params['target_speed'].get():.1f}")
    
    def on_range_change(self):
        self.log(f"检测范围设置为: {self.params['detection_range'].get():.0f}m")
    
    def on_scene_change(self):
        scene = self.scene_var.get()
        scene_names = {'harbor': '港口', 'open_sea': '开阔海域', 
                       'storm': '恶劣天气', 'night': '夜间'}
        self.log(f"切换场景: {scene_names.get(scene, scene)}")
    
    def apply_params(self):
        """应用参数并重启"""
        self.log("应用新参数...")
        self.stop_all()
        self.root.after(2000, self.start_all)
    
    def add_manual_target(self):
        """手动添加目标"""
        try:
            x = float(self.manual_x.get())
            y = float(self.manual_y.get())
            target_type = self.target_type.get()
            
            target_id = f"manual_{len(self.targets)}"
            self.targets[target_id] = {
                'x': x, 'y': y, 'z': 0,
                'type': target_type,
                'manual': True
            }
            
            self.log(f"添加目标: {target_id} ({target_type}) at ({x}, {y})")
            self.update_target_list()
            self.draw_visualization()
        except ValueError:
            messagebox.showerror("错误", "请输入有效的坐标值")
    
    def delete_selected_target(self):
        """删除选中的目标"""
        selection = self.target_tree.selection()
        if selection:
            item = self.target_tree.item(selection[0])
            target_id = item['values'][0]
            if target_id in self.targets:
                del self.targets[target_id]
                self.log(f"删除目标: {target_id}")
                self.update_target_list()
                self.draw_visualization()
    
    def clear_all_targets(self):
        """清空所有目标"""
        if messagebox.askyesno("确认", "确定要清空所有目标吗？"):
            self.targets.clear()
            self.tracks.clear()
            self.log("清空所有目标")
            self.update_target_list()
            self.draw_visualization()
    
    # ========== 可视化 ==========
    
    def draw_visualization(self):
        """绘制可视化"""
        self.canvas.delete('all')
        
        w = self.canvas.winfo_width()
        h = self.canvas.winfo_height()
        
        if w < 10 or h < 10:
            return
        
        cx, cy = w / 2, h / 2
        
        # 绘制网格
        self.draw_grid(cx, cy, w, h)
        
        # 绘制检测范围
        det_range = self.params['detection_range'].get()
        range_px = det_range * self.view_scale * 0.5
        self.canvas.create_oval(
            cx - range_px, cy - range_px, cx + range_px, cy + range_px,
            outline='#1a3a5c', dash=(5, 5), width=1
        )
        
        # 绘制船只（中心）
        self.draw_boat(cx, cy)
        
        # 绘制真值目标
        for tid, target in self.targets.items():
            self.draw_target(cx, cy, target, tid, is_track=False)
        
        # 绘制跟踪目标
        for tid, track in self.tracks.items():
            self.draw_target(cx, cy, track, tid, is_track=True)
    
    def draw_grid(self, cx, cy, w, h):
        """绘制网格"""
        grid_size = 100 * self.view_scale * 0.5
        
        # 垂直线
        x = cx + self.view_offset[0] % grid_size
        while x < w:
            self.canvas.create_line(x, 0, x, h, fill='#1a2a3a', width=1)
            x += grid_size
        x = cx + self.view_offset[0] % grid_size - grid_size
        while x > 0:
            self.canvas.create_line(x, 0, x, h, fill='#1a2a3a', width=1)
            x -= grid_size
        
        # 水平线
        y = cy + self.view_offset[1] % grid_size
        while y < h:
            self.canvas.create_line(0, y, w, y, fill='#1a2a3a', width=1)
            y += grid_size
        y = cy + self.view_offset[1] % grid_size - grid_size
        while y > 0:
            self.canvas.create_line(0, y, w, y, fill='#1a2a3a', width=1)
            y -= grid_size
        
        # 坐标轴
        self.canvas.create_line(0, cy, w, cy, fill='#2a3a4a', width=2)
        self.canvas.create_line(cx, 0, cx, h, fill='#2a3a4a', width=2)
    
    def draw_boat(self, cx, cy):
        """绘制船只"""
        size = 15
        points = [
            cx, cy - size,
            cx - size * 0.7, cy + size,
            cx + size * 0.7, cy + size
        ]
        self.canvas.create_polygon(points, fill='#00ff00', outline='white', width=2)
        self.canvas.create_text(cx, cy + size + 15, text="WAM-V", 
                               fill='#00ff00', font=('Arial', 8))
    
    def draw_target(self, cx, cy, target, tid, is_track=False):
        """绘制目标"""
        x = target.get('x', 0)
        y = target.get('y', 0)
        
        # 世界坐标转画布坐标
        px = cx + (x * self.view_scale * 0.5) + self.view_offset[0]
        py = cy - (y * self.view_scale * 0.5) + self.view_offset[1]
        
        # 判断是否在画布内
        if px < -50 or px > self.canvas.winfo_width() + 50:
            return
        if py < -50 or py > self.canvas.winfo_height() + 50:
            return
        
        size = 8
        target_type = target.get('type', 'unknown')
        
        if is_track:
            # 跟踪目标用圆圈
            color = '#00aaff'
            self.canvas.create_oval(px - size, py - size, px + size, py + size,
                                   outline=color, width=2)
            # 不确定性圈
            uncertainty = target.get('uncertainty', 10)
            u_size = uncertainty * self.view_scale * 0.5
            self.canvas.create_oval(px - u_size, py - u_size, px + u_size, py + u_size,
                                   outline=color, dash=(3, 3), width=1)
        else:
            # 真值目标用实心
            colors = {'boat': '#ff8800', 'buoy': '#ffff00', 'debris': '#ff4444'}
            color = colors.get(target_type, '#ffffff')
            
            if target_type == 'boat':
                # 三角形
                points = [px, py - size, px - size * 0.7, py + size, px + size * 0.7, py + size]
                self.canvas.create_polygon(points, fill=color, outline='white')
            elif target_type == 'buoy':
                # 菱形
                points = [px, py - size, px + size, py, px, py + size, px - size, py]
                self.canvas.create_polygon(points, fill=color, outline='white')
            else:
                # 圆形
                self.canvas.create_oval(px - size, py - size, px + size, py + size,
                                       fill=color, outline='white')
        
        # 标签
        label = tid[:8] if len(tid) > 8 else tid
        self.canvas.create_text(px, py - size - 8, text=label,
                               fill='white', font=('Arial', 7))
    
    def on_canvas_resize(self, event):
        self.draw_visualization()
    
    def on_mouse_wheel(self, event):
        if event.delta > 0:
            self.zoom(1.1)
        else:
            self.zoom(0.9)
    
    def on_mouse_wheel_linux(self, event, direction):
        self.zoom(1.1 if direction > 0 else 0.9)
    
    def zoom(self, factor):
        self.view_scale *= factor
        self.view_scale = max(0.1, min(10.0, self.view_scale))
        self.draw_visualization()
    
    def on_drag_start(self, event):
        self.drag_start = (event.x, event.y)
    
    def on_drag(self, event):
        if self.drag_start:
            dx = event.x - self.drag_start[0]
            dy = event.y - self.drag_start[1]
            self.view_offset[0] += dx
            self.view_offset[1] += dy
            self.drag_start = (event.x, event.y)
            self.draw_visualization()
    
    def on_drag_end(self, event):
        self.drag_start = None
    
    def on_double_click(self, event):
        """双击添加目标"""
        w = self.canvas.winfo_width()
        h = self.canvas.winfo_height()
        cx, cy = w / 2, h / 2
        
        # 画布坐标转世界坐标
        world_x = (event.x - cx - self.view_offset[0]) / (self.view_scale * 0.5)
        world_y = -(event.y - cy - self.view_offset[1]) / (self.view_scale * 0.5)
        
        target_id = f"click_{int(time.time())}"
        self.targets[target_id] = {
            'x': world_x, 'y': world_y, 'z': 0,
            'type': self.target_type.get(),
            'manual': True
        }
        
        self.log(f"添加目标: ({world_x:.1f}, {world_y:.1f})")
        self.update_target_list()
        self.draw_visualization()
    
    def reset_view(self):
        self.view_scale = 1.0
        self.view_offset = [0, 0]
        self.draw_visualization()
    
    def take_screenshot(self):
        """保存截图"""
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = self.base_path / "outputs" / f"screenshot_{timestamp}.ps"
        filename.parent.mkdir(parents=True, exist_ok=True)
        self.canvas.postscript(file=str(filename))
        self.log(f"截图已保存: {filename}")
    
    # ========== 数据更新 ==========
    
    def start_data_update(self):
        """启动数据更新线程"""
        def update_loop():
            while self.running:
                self.fetch_ros_data()
                time.sleep(0.5)
        
        threading.Thread(target=update_loop, daemon=True).start()
        
        # UI更新
        self.update_ui()
    
    def update_ui(self):
        """定期更新UI"""
        if not self.running:
            return
        
        self.draw_visualization()
        self.update_stats()
        
        self.root.after(200, self.update_ui)
    
    def fetch_ros_data(self):
        """从ROS获取数据"""
        try:
            # 获取真值数据
            result = subprocess.run(
                "source ~/vrx_ws/install/setup.bash && ros2 topic echo /gt/targets --once 2>/dev/null",
                shell=True, executable='/bin/bash',
                capture_output=True, text=True, timeout=2
            )
            
            if result.stdout and 'data:' in result.stdout:
                # 解析JSON
                import re
                match = re.search(r'data: "(.*)"', result.stdout, re.DOTALL)
                if match:
                    json_str = match.group(1).replace('\\n', '\n').replace('\\"', '"')
                    try:
                        data = json.loads(json_str)
                        for target in data.get('targets', []):
                            tid = target.get('id', f"gt_{len(self.targets)}")
                            self.targets[tid] = {
                                'x': target.get('x', 0),
                                'y': target.get('y', 0),
                                'z': target.get('z', 0),
                                'type': target.get('type', 'unknown')
                            }
                    except json.JSONDecodeError:
                        pass
            
            # 获取跟踪数据
            result = subprocess.run(
                "source ~/vrx_ws/install/setup.bash && ros2 topic echo /tracker/targets --once 2>/dev/null",
                shell=True, executable='/bin/bash',
                capture_output=True, text=True, timeout=2
            )
            
            if result.stdout and 'data:' in result.stdout:
                match = re.search(r'data: "(.*)"', result.stdout, re.DOTALL)
                if match:
                    json_str = match.group(1).replace('\\n', '\n').replace('\\"', '"')
                    try:
                        data = json.loads(json_str)
                        self.tracks.clear()
                        for track in data.get('tracks', []):
                            tid = track.get('track_id', f"track_{len(self.tracks)}")
                            self.tracks[tid] = {
                                'x': track.get('x', 0),
                                'y': track.get('y', 0),
                                'type': track.get('target_type', 'unknown'),
                                'uncertainty': track.get('uncertainty', 10)
                            }
                    except json.JSONDecodeError:
                        pass
                        
        except subprocess.TimeoutExpired:
            pass
        except Exception as e:
            pass
    
    def update_target_list(self):
        """更新目标列表"""
        self.target_tree.delete(*self.target_tree.get_children())
        
        for tid, target in self.targets.items():
            pos = f"({target.get('x', 0):.0f}, {target.get('y', 0):.0f})"
            status = "手动" if target.get('manual') else "自动"
            self.target_tree.insert('', 'end', values=(
                tid[:10], target.get('type', '?'), pos, status
            ))
    
    def update_stats(self):
        """更新统计"""
        self.stats_labels['targets'].config(text=str(len(self.targets)))
        self.stats_labels['tracks'].config(text=str(len(self.tracks)))
    
    def log(self, message):
        """添加日志"""
        timestamp = datetime.now().strftime("%H:%M:%S")
        self.log_text.insert('end', f"[{timestamp}] {message}\n")
        self.log_text.see('end')
    
    def on_closing(self):
        """关闭"""
        self.running = False
        self.stop_all()
        self.root.destroy()


def main():
    root = tk.Tk()
    app = VRXInteractivePanel(root)
    root.mainloop()


if __name__ == "__main__":
    main()
