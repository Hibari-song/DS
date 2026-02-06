#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX 真实仿真控制面板
连接真实的Gazebo传感器和船只控制
"""

import tkinter as tk
from tkinter import ttk, scrolledtext
import subprocess
import threading
import time
import json
import re
import os
from datetime import datetime
from pathlib import Path

class VRXRealPanel:
    def __init__(self, root):
        self.root = root
        self.root.title("🚢 VRX 真实仿真控制面板")
        self.root.geometry("1300x850")
        self.root.configure(bg='#1a1a2e')
        
        self.scripts_path = Path(os.path.expanduser("~/vrx_ws/zihao_env/scripts"))
        self.running = True
        
        # 船只状态
        self.boat_pose = {'x': 0, 'y': 0, 'z': 0, 'yaw': 0}
        
        # 传感器数据
        self.sensor_data = {
            'gps': 'N/A',
            'imu': 'N/A',
            'lidar': 'N/A',
        }
        
        # 目标数据
        self.targets = {}
        self.tracks = {}
        
        # 视图参数
        self.view_scale = 2.0
        self.view_offset = [0, 0]
        self.drag_start = None
        
        # 推力控制
        self.left_thrust = tk.DoubleVar(value=0)
        self.right_thrust = tk.DoubleVar(value=0)
        
        self.create_ui()
        self.start_updates()
        
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
    
    def create_ui(self):
        # 标题
        header = tk.Frame(self.root, bg='#1a1a2e')
        header.pack(fill='x', padx=10, pady=5)
        
        tk.Label(header, text="🚢 VRX 真实仿真控制面板", 
                font=('Arial', 16, 'bold'), bg='#1a1a2e', fg='#00fff5').pack(side='left')
        
        self.status_lbl = tk.Label(header, text="● VRX 运行中", 
                                   font=('Arial', 10), bg='#1a1a2e', fg='#00ff00')
        self.status_lbl.pack(side='right')
        
        # 主区域
        main = tk.Frame(self.root, bg='#1a1a2e')
        main.pack(fill='both', expand=True, padx=10, pady=5)
        
        # 左侧：控制
        left = tk.Frame(main, bg='#16213e', width=300)
        left.pack(side='left', fill='y', padx=5)
        left.pack_propagate(False)
        self.create_controls(left)
        
        # 中间：可视化
        center = tk.Frame(main, bg='#0a1628')
        center.pack(side='left', fill='both', expand=True, padx=5)
        self.create_visualization(center)
        
        # 右侧：状态
        right = tk.Frame(main, bg='#16213e', width=280)
        right.pack(side='right', fill='y', padx=5)
        right.pack_propagate(False)
        self.create_status(right)
    
    def create_controls(self, parent):
        # === 船只控制 ===
        tk.Label(parent, text="🚤 船只控制", font=('Arial', 12, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=10)
        
        # 推力控制
        thrust_frame = tk.Frame(parent, bg='#16213e')
        thrust_frame.pack(fill='x', padx=10, pady=5)
        
        # 左推进器
        tk.Label(thrust_frame, text="左推进器:", bg='#16213e', fg='white').pack(anchor='w')
        self.left_scale = tk.Scale(thrust_frame, from_=-1000, to=1000, orient='horizontal',
                                   variable=self.left_thrust, bg='#16213e', fg='white',
                                   highlightthickness=0, command=lambda v: self.send_thrust())
        self.left_scale.pack(fill='x')
        
        # 右推进器
        tk.Label(thrust_frame, text="右推进器:", bg='#16213e', fg='white').pack(anchor='w')
        self.right_scale = tk.Scale(thrust_frame, from_=-1000, to=1000, orient='horizontal',
                                    variable=self.right_thrust, bg='#16213e', fg='white',
                                    highlightthickness=0, command=lambda v: self.send_thrust())
        self.right_scale.pack(fill='x')
        
        # 快捷按钮
        btn_frame = tk.Frame(parent, bg='#16213e')
        btn_frame.pack(fill='x', padx=10, pady=10)
        
        tk.Button(btn_frame, text="⬆️ 前进", bg='#00aa00', fg='white',
                 command=lambda: self.set_thrust(500, 500)).pack(fill='x', pady=2)
        tk.Button(btn_frame, text="⬇️ 后退", bg='#aa6600', fg='white',
                 command=lambda: self.set_thrust(-500, -500)).pack(fill='x', pady=2)
        tk.Button(btn_frame, text="↩️ 左转", bg='#0066aa', fg='white',
                 command=lambda: self.set_thrust(-300, 300)).pack(fill='x', pady=2)
        tk.Button(btn_frame, text="↪️ 右转", bg='#0066aa', fg='white',
                 command=lambda: self.set_thrust(300, -300)).pack(fill='x', pady=2)
        tk.Button(btn_frame, text="⏹️ 停止", bg='#aa0000', fg='white',
                 command=lambda: self.set_thrust(0, 0)).pack(fill='x', pady=2)
        
        # 分隔线
        tk.Frame(parent, bg='#00fff5', height=2).pack(fill='x', padx=10, pady=15)
        
        # === 目标跟踪模块 ===
        tk.Label(parent, text="🎯 目标跟踪", font=('Arial', 12, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=5)
        
        # 模块状态
        module_frame = tk.Frame(parent, bg='#16213e')
        module_frame.pack(fill='x', padx=10, pady=5)
        
        # 目标生成
        f1 = tk.Frame(module_frame, bg='#16213e')
        f1.pack(fill='x', pady=3)
        tk.Label(f1, text="目标生成", bg='#16213e', fg='white', width=10).pack(side='left')
        self.spawn_lbl = tk.Label(f1, text="停止", bg='#16213e', fg='#ff4444', width=6)
        self.spawn_lbl.pack(side='left')
        tk.Button(f1, text="▶", width=3, command=self.start_spawn).pack(side='right', padx=1)
        tk.Button(f1, text="■", width=3, command=self.stop_spawn).pack(side='right', padx=1)
        
        # 跟踪器
        f2 = tk.Frame(module_frame, bg='#16213e')
        f2.pack(fill='x', pady=3)
        tk.Label(f2, text="跟踪器", bg='#16213e', fg='white', width=10).pack(side='left')
        self.tracker_lbl = tk.Label(f2, text="停止", bg='#16213e', fg='#ff4444', width=6)
        self.tracker_lbl.pack(side='left')
        tk.Button(f2, text="▶", width=3, command=self.start_tracker).pack(side='right', padx=1)
        tk.Button(f2, text="■", width=3, command=self.stop_tracker).pack(side='right', padx=1)
        
        # 目标数量
        num_frame = tk.Frame(parent, bg='#16213e')
        num_frame.pack(fill='x', padx=10, pady=10)
        tk.Label(num_frame, text="目标数量:", bg='#16213e', fg='white').pack(side='left')
        self.num_targets = tk.IntVar(value=5)
        tk.Spinbox(num_frame, from_=1, to=20, width=5, textvariable=self.num_targets).pack(side='right')
        
        # 快捷启动
        tk.Button(parent, text="🚀 启动跟踪系统", bg='#00aa00', fg='white',
                 font=('Arial', 11, 'bold'), command=self.start_tracking_system).pack(fill='x', padx=10, pady=5)
        tk.Button(parent, text="⏹️ 停止跟踪系统", bg='#aa0000', fg='white',
                 font=('Arial', 11, 'bold'), command=self.stop_tracking_system).pack(fill='x', padx=10, pady=2)
        
        # 日志
        tk.Label(parent, text="📜 操作日志", font=('Arial', 11, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=10)
        
        self.log = scrolledtext.ScrolledText(parent, height=8, bg='#0a1628', fg='#00ff00',
                                             font=('Consolas', 8), width=30)
        self.log.pack(fill='x', padx=10, pady=5)
    
    def create_visualization(self, parent):
        tk.Label(parent, text="📍 实时态势图 (滚轮缩放, 拖动平移)", 
                bg='#0a1628', fg='#00fff5', font=('Arial', 10)).pack(pady=5)
        
        self.canvas = tk.Canvas(parent, bg='#0a1628', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)
        
        # 绑定事件
        self.canvas.bind('<Button-4>', lambda e: self.zoom(1.1))
        self.canvas.bind('<Button-5>', lambda e: self.zoom(0.9))
        self.canvas.bind('<MouseWheel>', lambda e: self.zoom(1.1 if e.delta > 0 else 0.9))
        self.canvas.bind('<ButtonPress-1>', lambda e: setattr(self, 'drag_start', (e.x, e.y)))
        self.canvas.bind('<B1-Motion>', self.on_drag)
        
        # 工具栏
        toolbar = tk.Frame(parent, bg='#0a1628')
        toolbar.pack(fill='x', pady=5)
        tk.Button(toolbar, text="🔍+", command=lambda: self.zoom(1.2)).pack(side='left', padx=2)
        tk.Button(toolbar, text="🔍-", command=lambda: self.zoom(0.8)).pack(side='left', padx=2)
        tk.Button(toolbar, text="🏠 重置", command=self.reset_view).pack(side='left', padx=5)
        tk.Button(toolbar, text="🎯 跟随船只", command=self.follow_boat).pack(side='left', padx=2)
        
        # 图例
        legend = tk.Frame(toolbar, bg='#0a1628')
        legend.pack(side='right')
        for text in ["🟢WAM-V", "🟡目标", "🔵跟踪"]:
            tk.Label(legend, text=text, bg='#0a1628', fg='white', font=('Arial', 9)).pack(side='left', padx=5)
    
    def create_status(self, parent):
        # === 船只状态 ===
        tk.Label(parent, text="🚢 船只状态", font=('Arial', 12, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=10)
        
        pose_frame = tk.Frame(parent, bg='#16213e')
        pose_frame.pack(fill='x', padx=10)
        
        self.pose_labels = {}
        for key, name in [('x', 'X'), ('y', 'Y'), ('yaw', '航向')]:
            row = tk.Frame(pose_frame, bg='#16213e')
            row.pack(fill='x', pady=2)
            tk.Label(row, text=f"{name}:", bg='#16213e', fg='white', width=8).pack(side='left')
            self.pose_labels[key] = tk.Label(row, text="0.0", bg='#16213e', fg='#00ff00')
            self.pose_labels[key].pack(side='right')
        
        # === 传感器状态 ===
        tk.Label(parent, text="📡 传感器数据", font=('Arial', 12, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=10)
        
        sensor_frame = tk.Frame(parent, bg='#16213e')
        sensor_frame.pack(fill='x', padx=10)
        
        self.sensor_labels = {}
        for key, name in [('gps', 'GPS'), ('imu', 'IMU'), ('lidar', 'LiDAR'), ('camera', '相机')]:
            row = tk.Frame(sensor_frame, bg='#16213e')
            row.pack(fill='x', pady=2)
            tk.Label(row, text=f"{name}:", bg='#16213e', fg='white', width=8).pack(side='left')
            self.sensor_labels[key] = tk.Label(row, text="--", bg='#16213e', fg='#888888')
            self.sensor_labels[key].pack(side='right')
        
        # === 跟踪统计 ===
        tk.Label(parent, text="📊 跟踪统计", font=('Arial', 12, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=10)
        
        stats_frame = tk.Frame(parent, bg='#16213e')
        stats_frame.pack(fill='x', padx=10)
        
        self.stats_labels = {}
        for key, name in [('targets', '目标数'), ('tracks', '跟踪数'), ('fps', '更新率')]:
            row = tk.Frame(stats_frame, bg='#16213e')
            row.pack(fill='x', pady=2)
            tk.Label(row, text=f"{name}:", bg='#16213e', fg='white', width=8).pack(side='left')
            self.stats_labels[key] = tk.Label(row, text="0", bg='#16213e', fg='#00ff00')
            self.stats_labels[key].pack(side='right')
        
        # === 目标列表 ===
        tk.Label(parent, text="📋 检测目标", font=('Arial', 12, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=10)
        
        list_frame = tk.Frame(parent, bg='#16213e')
        list_frame.pack(fill='both', expand=True, padx=10, pady=5)
        
        self.target_list = tk.Listbox(list_frame, bg='#0a1628', fg='#00ff00',
                                      font=('Consolas', 9), height=10)
        self.target_list.pack(fill='both', expand=True)
    
    # ===== 船只控制 =====
    
    def set_thrust(self, left, right):
        self.left_thrust.set(left)
        self.right_thrust.set(right)
        self.send_thrust()
    
    def send_thrust(self):
        left = self.left_thrust.get()
        right = self.right_thrust.get()
        
        threading.Thread(target=lambda: subprocess.run(
            f"source ~/vrx_ws/install/setup.bash && "
            f"ros2 topic pub --once /wamv/thrusters/left/thrust std_msgs/msg/Float64 '{{data: {left}}}' 2>/dev/null",
            shell=True, executable='/bin/bash', capture_output=True
        ), daemon=True).start()
        
        threading.Thread(target=lambda: subprocess.run(
            f"source ~/vrx_ws/install/setup.bash && "
            f"ros2 topic pub --once /wamv/thrusters/right/thrust std_msgs/msg/Float64 '{{data: {right}}}' 2>/dev/null",
            shell=True, executable='/bin/bash', capture_output=True
        ), daemon=True).start()
    
    # ===== 目标跟踪模块 =====
    
    def run_cmd(self, cmd):
        return subprocess.Popen(
            f"source ~/vrx_ws/install/setup.bash && {cmd}",
            shell=True, executable='/bin/bash',
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
    
    def start_spawn(self):
        num = self.num_targets.get()
        self.run_cmd(f"python3 {self.scripts_path}/spawn_targets.py --num {num} --seed {int(time.time())}")
        self.spawn_lbl.config(text="运行", fg='#00ff00')
        self.add_log(f"启动目标生成: {num}个")
    
    def stop_spawn(self):
        subprocess.run("pkill -f spawn_targets", shell=True, stderr=subprocess.DEVNULL)
        self.spawn_lbl.config(text="停止", fg='#ff4444')
        self.add_log("停止目标生成")
    
    def start_tracker(self):
        self.run_cmd(f"python3 {self.scripts_path}/target_tracker.py")
        self.tracker_lbl.config(text="运行", fg='#00ff00')
        self.add_log("启动目标跟踪")
    
    def stop_tracker(self):
        subprocess.run("pkill -f target_tracker", shell=True, stderr=subprocess.DEVNULL)
        self.tracker_lbl.config(text="停止", fg='#ff4444')
        self.add_log("停止目标跟踪")
    
    def start_tracking_system(self):
        self.add_log("🚀 启动跟踪系统...")
        # 先启动GT发布
        self.run_cmd(f"python3 {self.scripts_path}/gt_publisher.py")
        self.root.after(1000, self.start_spawn)
        self.root.after(3000, self.start_tracker)
        self.root.after(4000, lambda: self.add_log("✅ 跟踪系统启动完成"))
    
    def stop_tracking_system(self):
        self.add_log("停止跟踪系统...")
        self.stop_tracker()
        self.stop_spawn()
        subprocess.run("pkill -f gt_publisher", shell=True, stderr=subprocess.DEVNULL)
        self.targets.clear()
        self.tracks.clear()
        self.add_log("✅ 跟踪系统已停止")
    
    # ===== 可视化 =====
    
    def draw(self):
        self.canvas.delete('all')
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w < 10: return
        
        cx = w/2 + self.view_offset[0]
        cy = h/2 + self.view_offset[1]
        
        # 网格
        grid = 50 * self.view_scale
        for i in range(-20, 21):
            x = cx + i * grid
            y = cy + i * grid
            self.canvas.create_line(x, 0, x, h, fill='#1a2a3a')
            self.canvas.create_line(0, y, w, y, fill='#1a2a3a')
        
        # 坐标轴
        self.canvas.create_line(0, cy, w, cy, fill='#2a4a6a', width=2)
        self.canvas.create_line(cx, 0, cx, h, fill='#2a4a6a', width=2)
        
        # 比例尺
        self.canvas.create_text(10, h-10, text=f"比例: {50/self.view_scale:.0f}m", 
                               fill='white', anchor='sw', font=('Arial', 8))
        
        # 船只
        bx = cx + self.boat_pose['x'] * self.view_scale
        by = cy - self.boat_pose['y'] * self.view_scale
        
        # 船体（三角形）
        import math
        yaw = self.boat_pose.get('yaw', 0)
        size = 20
        points = []
        for angle in [0, 140, -140]:
            rad = math.radians(angle + yaw)
            px = bx + size * math.sin(rad)
            py = by - size * math.cos(rad)
            points.extend([px, py])
        
        self.canvas.create_polygon(points, fill='#00ff00', outline='white', width=2)
        self.canvas.create_text(bx, by + 30, text="WAM-V", fill='#00ff00', font=('Arial', 9))
        
        # 传感器范围（虚线圆）
        for r, color in [(100, '#1a3a5a'), (200, '#0a2a4a')]:
            r_px = r * self.view_scale
            self.canvas.create_oval(bx-r_px, by-r_px, bx+r_px, by+r_px, 
                                   outline=color, dash=(5,5))
        
        # 真值目标
        for tid, t in self.targets.items():
            px = cx + t['x'] * self.view_scale
            py = cy - t['y'] * self.view_scale
            self.canvas.create_oval(px-8, py-8, px+8, py+8, fill='#ffff00', outline='white')
            self.canvas.create_text(px, py-15, text=tid[:6], fill='white', font=('Arial', 7))
        
        # 跟踪目标
        for tid, t in self.tracks.items():
            px = cx + t['x'] * self.view_scale
            py = cy - t['y'] * self.view_scale
            self.canvas.create_oval(px-10, py-10, px+10, py+10, outline='#00aaff', width=2)
            # 速度箭头
            if 'vx' in t and 'vy' in t:
                vx, vy = t['vx'], t['vy']
                scale = 5
                self.canvas.create_line(px, py, px + vx*scale, py - vy*scale, 
                                        fill='#00aaff', arrow='last')
    
    def zoom(self, factor):
        self.view_scale = max(0.2, min(10.0, self.view_scale * factor))
    
    def on_drag(self, event):
        if self.drag_start:
            dx, dy = event.x - self.drag_start[0], event.y - self.drag_start[1]
            self.view_offset[0] += dx
            self.view_offset[1] += dy
            self.drag_start = (event.x, event.y)
    
    def reset_view(self):
        self.view_scale = 2.0
        self.view_offset = [0, 0]
    
    def follow_boat(self):
        self.view_offset = [-self.boat_pose['x'] * self.view_scale, 
                           self.boat_pose['y'] * self.view_scale]
    
    # ===== 数据更新 =====
    
    def start_updates(self):
        def update_loop():
            while self.running:
                self.fetch_all_data()
                time.sleep(0.3)
        
        threading.Thread(target=update_loop, daemon=True).start()
        self.ui_update()
    
    def ui_update(self):
        if not self.running:
            return
        
        self.draw()
        self.update_ui_labels()
        self.root.after(100, self.ui_update)
    
    def fetch_all_data(self):
        # 获取船只位姿
        try:
            result = subprocess.run(
                "source ~/vrx_ws/install/setup.bash && ros2 topic echo /wamv/pose --once 2>/dev/null | head -20",
                shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=1
            )
            if 'position:' in result.stdout:
                # 解析位置
                for line in result.stdout.split('\n'):
                    if 'x:' in line and 'position' not in line:
                        try:
                            val = float(line.split(':')[1].strip())
                            if 'x:' in line and self.boat_pose['x'] == 0:
                                self.boat_pose['x'] = val
                        except: pass
                # 简单解析
                match = re.search(r'position:.*?x:\s*([-\d.]+).*?y:\s*([-\d.]+)', result.stdout, re.DOTALL)
                if match:
                    self.boat_pose['x'] = float(match.group(1))
                    self.boat_pose['y'] = float(match.group(2))
        except: pass
        
        # 检查传感器状态
        for topic, key in [
            ('/wamv/sensors/gps/gps/fix', 'gps'),
            ('/wamv/sensors/imu/imu/data', 'imu'),
            ('/wamv/sensors/lidars/lidar_wamv_sensor/scan', 'lidar'),
            ('/wamv/sensors/cameras/front_left_camera_sensor/image_raw', 'camera'),
        ]:
            try:
                result = subprocess.run(
                    f"source ~/vrx_ws/install/setup.bash && ros2 topic hz {topic} --window 3 2>&1 | head -1",
                    shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=2
                )
                if 'average rate:' in result.stdout:
                    match = re.search(r'average rate:\s*([\d.]+)', result.stdout)
                    if match:
                        self.sensor_data[key] = f"{float(match.group(1)):.1f} Hz"
            except: pass
        
        # 获取GT目标
        try:
            result = subprocess.run(
                "source ~/vrx_ws/install/setup.bash && ros2 topic echo /gt/targets --once 2>/dev/null | head -30",
                shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=1
            )
            if 'data:' in result.stdout:
                for m in re.finditer(r'"id":\s*"([^"]+)".*?"x":\s*([-\d.]+).*?"y":\s*([-\d.]+)', result.stdout, re.DOTALL):
                    tid, x, y = m.groups()
                    self.targets[tid] = {'x': float(x), 'y': float(y)}
        except: pass
        
        # 获取跟踪结果
        try:
            result = subprocess.run(
                "source ~/vrx_ws/install/setup.bash && ros2 topic echo /tracker/targets --once 2>/dev/null | head -40",
                shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=1
            )
            if 'data:' in result.stdout:
                self.tracks.clear()
                for m in re.finditer(r'"track_id":\s*"([^"]+)".*?"x":\s*([-\d.]+).*?"y":\s*([-\d.]+).*?"vx":\s*([-\d.]+).*?"vy":\s*([-\d.]+)', result.stdout, re.DOTALL):
                    tid, x, y, vx, vy = m.groups()
                    self.tracks[tid] = {'x': float(x), 'y': float(y), 'vx': float(vx), 'vy': float(vy)}
        except: pass
    
    def update_ui_labels(self):
        # 船只位姿
        self.pose_labels['x'].config(text=f"{self.boat_pose['x']:.1f} m")
        self.pose_labels['y'].config(text=f"{self.boat_pose['y']:.1f} m")
        self.pose_labels['yaw'].config(text=f"{self.boat_pose['yaw']:.1f}°")
        
        # 传感器状态
        for key, lbl in self.sensor_labels.items():
            val = self.sensor_data.get(key, '--')
            if val != '--' and 'Hz' in str(val):
                lbl.config(text=val, fg='#00ff00')
            else:
                lbl.config(text='--', fg='#888888')
        
        # 统计
        self.stats_labels['targets'].config(text=str(len(self.targets)))
        self.stats_labels['tracks'].config(text=str(len(self.tracks)))
        self.stats_labels['fps'].config(text="10 Hz")
        
        # 目标列表
        self.target_list.delete(0, tk.END)
        for tid, t in list(self.targets.items())[:10]:
            dist = ((t['x'] - self.boat_pose['x'])**2 + (t['y'] - self.boat_pose['y'])**2)**0.5
            self.target_list.insert(tk.END, f"{tid[:8]}: ({t['x']:.0f}, {t['y']:.0f}) D={dist:.0f}m")
    
    def add_log(self, msg):
        ts = datetime.now().strftime("%H:%M:%S")
        self.log.insert('end', f"[{ts}] {msg}\n")
        self.log.see('end')
    
    def on_close(self):
        self.running = False
        self.stop_tracking_system()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = VRXRealPanel(root)
    root.mainloop()
