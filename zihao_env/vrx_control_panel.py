#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX 环境控制面板
用于控制船只、传感器监控、天气调节等
"""

import tkinter as tk
from tkinter import ttk, messagebox
import subprocess
import threading
import json
import re
import os
import signal

class VRXControlPanel:
    def __init__(self, root):
        self.root = root
        self.root.title("🚢 VRX 多传感器融合环境控制面板")
        self.root.geometry("800x700")
        self.root.configure(bg='#2b2b2b')
        
        # 状态变量
        self.thrust_value = tk.IntVar(value=0)
        self.wave_gain = tk.DoubleVar(value=0.8)
        self.is_driving = False
        self.drive_process = None
        self.update_thread = None
        self.running = True
        
        # 创建样式
        self.setup_styles()
        
        # 创建界面
        self.create_widgets()
        
        # 启动传感器数据更新
        self.start_sensor_update()
        
        # 绑定关闭事件
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)
    
    def setup_styles(self):
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('Title.TLabel', font=('Arial', 14, 'bold'), 
                       background='#2b2b2b', foreground='white')
        style.configure('Info.TLabel', font=('Consolas', 10), 
                       background='#3c3c3c', foreground='#00ff00')
        style.configure('TFrame', background='#2b2b2b')
        style.configure('Card.TFrame', background='#3c3c3c')
        style.configure('TButton', font=('Arial', 10))
        style.configure('Start.TButton', font=('Arial', 12, 'bold'))
        style.configure('TScale', background='#2b2b2b')
        style.configure('TLabelframe', background='#2b2b2b', foreground='white')
        style.configure('TLabelframe.Label', background='#2b2b2b', 
                       foreground='#00aaff', font=('Arial', 11, 'bold'))
    
    def create_widgets(self):
        # 主标题
        title = ttk.Label(self.root, text="🚢 VRX 多传感器融合环境控制面板", 
                         style='Title.TLabel')
        title.pack(pady=10)
        
        # 创建notebook标签页
        notebook = ttk.Notebook(self.root)
        notebook.pack(fill='both', expand=True, padx=10, pady=5)
        
        # 标签页1: 船只控制
        self.create_boat_control_tab(notebook)
        
        # 标签页2: 传感器数据
        self.create_sensor_tab(notebook)
        
        # 标签页3: 环境控制
        self.create_environment_tab(notebook)
        
        # 标签页4: 快捷操作
        self.create_quick_actions_tab(notebook)
        
        # 状态栏
        self.status_var = tk.StringVar(value="就绪")
        status_bar = ttk.Label(self.root, textvariable=self.status_var, 
                              relief='sunken', anchor='w')
        status_bar.pack(fill='x', side='bottom', padx=10, pady=5)
    
    def create_boat_control_tab(self, notebook):
        frame = ttk.Frame(notebook, style='TFrame')
        notebook.add(frame, text='🚤 船只控制')
        
        # 推力控制
        thrust_frame = ttk.LabelFrame(frame, text="推力控制", padding=15)
        thrust_frame.pack(fill='x', padx=20, pady=10)
        
        # 推力滑块
        ttk.Label(thrust_frame, text="推力值:", foreground='white', 
                 background='#2b2b2b').pack(anchor='w')
        
        slider_frame = ttk.Frame(thrust_frame)
        slider_frame.pack(fill='x', pady=5)
        
        ttk.Label(slider_frame, text="-2000", foreground='gray',
                 background='#2b2b2b').pack(side='left')
        
        self.thrust_slider = ttk.Scale(slider_frame, from_=-2000, to=2000,
                                       variable=self.thrust_value, orient='horizontal',
                                       command=self.on_thrust_change)
        self.thrust_slider.pack(side='left', fill='x', expand=True, padx=10)
        
        ttk.Label(slider_frame, text="2000", foreground='gray',
                 background='#2b2b2b').pack(side='left')
        
        # 推力数值显示
        self.thrust_label = ttk.Label(thrust_frame, text="当前推力: 0", 
                                      foreground='#00ff00', background='#2b2b2b',
                                      font=('Arial', 12, 'bold'))
        self.thrust_label.pack(pady=5)
        
        # 预设按钮
        preset_frame = ttk.Frame(thrust_frame)
        preset_frame.pack(fill='x', pady=10)
        
        presets = [("停止", 0), ("慢速", 500), ("中速", 1000), 
                   ("快速", 1500), ("全速", 2000)]
        for text, value in presets:
            btn = ttk.Button(preset_frame, text=text, 
                            command=lambda v=value: self.set_thrust(v))
            btn.pack(side='left', expand=True, padx=2)
        
        # 倒车按钮
        reverse_frame = ttk.Frame(thrust_frame)
        reverse_frame.pack(fill='x', pady=5)
        
        ttk.Button(reverse_frame, text="⬅️ 左转", 
                  command=self.turn_left).pack(side='left', expand=True, padx=2)
        ttk.Button(reverse_frame, text="🔄 倒车", 
                  command=lambda: self.set_thrust(-1000)).pack(side='left', expand=True, padx=2)
        ttk.Button(reverse_frame, text="➡️ 右转", 
                  command=self.turn_right).pack(side='left', expand=True, padx=2)
        
        # 控制按钮
        control_frame = ttk.Frame(thrust_frame)
        control_frame.pack(fill='x', pady=15)
        
        self.start_btn = ttk.Button(control_frame, text="▶️ 开始驾驶", 
                                   command=self.toggle_driving,
                                   style='Start.TButton')
        self.start_btn.pack(side='left', expand=True, padx=10, ipady=10)
        
        ttk.Button(control_frame, text="🛑 紧急停止", 
                  command=self.emergency_stop).pack(side='left', expand=True, padx=10, ipady=10)
        
        # 位置信息
        pos_frame = ttk.LabelFrame(frame, text="船只位置", padding=15)
        pos_frame.pack(fill='x', padx=20, pady=10)
        
        self.pos_label = ttk.Label(pos_frame, text="X: --  Y: --  Z: --", 
                                   style='Info.TLabel', font=('Consolas', 12))
        self.pos_label.pack(fill='x', pady=5)
        
        ttk.Button(pos_frame, text="📍 定位到船只", 
                  command=self.move_camera_to_boat).pack(pady=5)
    
    def create_sensor_tab(self, notebook):
        frame = ttk.Frame(notebook, style='TFrame')
        notebook.add(frame, text='📡 传感器数据')
        
        # GPS 数据
        gps_frame = ttk.LabelFrame(frame, text="🛰️ GPS 定位", padding=10)
        gps_frame.pack(fill='x', padx=20, pady=10)
        
        self.gps_text = tk.Text(gps_frame, height=5, bg='#1e1e1e', fg='#00ff00',
                                font=('Consolas', 10), state='disabled')
        self.gps_text.pack(fill='x')
        
        # IMU 数据
        imu_frame = ttk.LabelFrame(frame, text="📐 IMU 惯性测量", padding=10)
        imu_frame.pack(fill='x', padx=20, pady=10)
        
        self.imu_text = tk.Text(imu_frame, height=6, bg='#1e1e1e', fg='#00ff00',
                                font=('Consolas', 10), state='disabled')
        self.imu_text.pack(fill='x')
        
        # 传感器状态
        status_frame = ttk.LabelFrame(frame, text="传感器状态", padding=10)
        status_frame.pack(fill='x', padx=20, pady=10)
        
        sensors = ["前左相机", "前右相机", "左侧相机", "右侧相机", 
                   "激光雷达", "GPS", "IMU"]
        
        self.sensor_indicators = {}
        for i, sensor in enumerate(sensors):
            row = i // 4
            col = i % 4
            indicator_frame = ttk.Frame(status_frame)
            indicator_frame.grid(row=row, column=col, padx=10, pady=5)
            
            canvas = tk.Canvas(indicator_frame, width=15, height=15, 
                             bg='#2b2b2b', highlightthickness=0)
            canvas.pack(side='left')
            led = canvas.create_oval(2, 2, 13, 13, fill='#00ff00')
            self.sensor_indicators[sensor] = (canvas, led)
            
            ttk.Label(indicator_frame, text=sensor, foreground='white',
                     background='#2b2b2b').pack(side='left', padx=5)
        
        # 刷新按钮
        ttk.Button(frame, text="🔄 刷新传感器数据", 
                  command=self.refresh_sensors).pack(pady=10)
    
    def create_environment_tab(self, notebook):
        frame = ttk.Frame(notebook, style='TFrame')
        notebook.add(frame, text='🌊 环境控制')
        
        # 波浪控制
        wave_frame = ttk.LabelFrame(frame, text="🌊 波浪设置", padding=15)
        wave_frame.pack(fill='x', padx=20, pady=10)
        
        ttk.Label(wave_frame, text="波浪强度 (gain):", foreground='white',
                 background='#2b2b2b').pack(anchor='w')
        
        wave_slider_frame = ttk.Frame(wave_frame)
        wave_slider_frame.pack(fill='x', pady=5)
        
        ttk.Label(wave_slider_frame, text="0", foreground='gray',
                 background='#2b2b2b').pack(side='left')
        
        self.wave_slider = ttk.Scale(wave_slider_frame, from_=0, to=2.0,
                                     variable=self.wave_gain, orient='horizontal')
        self.wave_slider.pack(side='left', fill='x', expand=True, padx=10)
        
        ttk.Label(wave_slider_frame, text="2.0", foreground='gray',
                 background='#2b2b2b').pack(side='left')
        
        self.wave_label = ttk.Label(wave_frame, text="当前: 0.8", 
                                    foreground='#00aaff', background='#2b2b2b')
        self.wave_label.pack()
        
        wave_presets = ttk.Frame(wave_frame)
        wave_presets.pack(fill='x', pady=10)
        
        for text, value in [("平静", 0.3), ("轻浪", 0.6), ("中浪", 1.0), 
                            ("大浪", 1.5), ("风暴", 2.0)]:
            ttk.Button(wave_presets, text=text,
                      command=lambda v=value: self.set_wave(v)).pack(side='left', expand=True, padx=2)
        
        # 风力控制
        wind_frame = ttk.LabelFrame(frame, text="💨 风力设置", padding=15)
        wind_frame.pack(fill='x', padx=20, pady=10)
        
        self.wind_speed = tk.DoubleVar(value=5.0)
        
        ttk.Label(wind_frame, text="风速 (m/s):", foreground='white',
                 background='#2b2b2b').pack(anchor='w')
        
        wind_slider_frame = ttk.Frame(wind_frame)
        wind_slider_frame.pack(fill='x', pady=5)
        
        ttk.Label(wind_slider_frame, text="0", foreground='gray',
                 background='#2b2b2b').pack(side='left')
        
        self.wind_slider = ttk.Scale(wind_slider_frame, from_=0, to=20,
                                     variable=self.wind_speed, orient='horizontal')
        self.wind_slider.pack(side='left', fill='x', expand=True, padx=10)
        
        ttk.Label(wind_slider_frame, text="20", foreground='gray',
                 background='#2b2b2b').pack(side='left')
        
        self.wind_label = ttk.Label(wind_frame, text="当前: 5.0 m/s", 
                                    foreground='#00aaff', background='#2b2b2b')
        self.wind_label.pack()
        
        # 环境预设
        preset_frame = ttk.LabelFrame(frame, text="🎬 环境预设", padding=15)
        preset_frame.pack(fill='x', padx=20, pady=10)
        
        presets_row1 = ttk.Frame(preset_frame)
        presets_row1.pack(fill='x', pady=5)
        
        ttk.Button(presets_row1, text="☀️ 晴朗平静", 
                  command=lambda: self.apply_preset('calm')).pack(side='left', expand=True, padx=2)
        ttk.Button(presets_row1, text="🌤️ 微风细浪", 
                  command=lambda: self.apply_preset('light')).pack(side='left', expand=True, padx=2)
        ttk.Button(presets_row1, text="🌊 中等海况", 
                  command=lambda: self.apply_preset('moderate')).pack(side='left', expand=True, padx=2)
        
        presets_row2 = ttk.Frame(preset_frame)
        presets_row2.pack(fill='x', pady=5)
        
        ttk.Button(presets_row2, text="⛈️ 恶劣天气", 
                  command=lambda: self.apply_preset('harsh')).pack(side='left', expand=True, padx=2)
        ttk.Button(presets_row2, text="🌪️ 极端风暴", 
                  command=lambda: self.apply_preset('storm')).pack(side='left', expand=True, padx=2)
        ttk.Button(presets_row2, text="🌫️ 浓雾环境", 
                  command=lambda: self.apply_preset('foggy')).pack(side='left', expand=True, padx=2)
    
    def create_quick_actions_tab(self, notebook):
        frame = ttk.Frame(notebook, style='TFrame')
        notebook.add(frame, text='⚡ 快捷操作')
        
        # 仿真控制
        sim_frame = ttk.LabelFrame(frame, text="仿真控制", padding=15)
        sim_frame.pack(fill='x', padx=20, pady=10)
        
        sim_btns = ttk.Frame(sim_frame)
        sim_btns.pack(fill='x')
        
        ttk.Button(sim_btns, text="▶️ 启动仿真", 
                  command=self.start_simulation).pack(side='left', expand=True, padx=5, ipady=5)
        ttk.Button(sim_btns, text="⏹️ 停止仿真", 
                  command=self.stop_simulation).pack(side='left', expand=True, padx=5, ipady=5)
        ttk.Button(sim_btns, text="🔄 重启仿真", 
                  command=self.restart_simulation).pack(side='left', expand=True, padx=5, ipady=5)
        
        # 数据记录
        record_frame = ttk.LabelFrame(frame, text="数据记录", padding=15)
        record_frame.pack(fill='x', padx=20, pady=10)
        
        self.recording = False
        self.record_btn = ttk.Button(record_frame, text="⏺️ 开始录制 (rosbag)", 
                                     command=self.toggle_recording)
        self.record_btn.pack(fill='x', pady=5)
        
        ttk.Label(record_frame, text="录制所有传感器数据用于算法验证",
                 foreground='gray', background='#2b2b2b').pack()
        
        # 视角控制
        view_frame = ttk.LabelFrame(frame, text="视角控制", padding=15)
        view_frame.pack(fill='x', padx=20, pady=10)
        
        view_btns = ttk.Frame(view_frame)
        view_btns.pack(fill='x')
        
        ttk.Button(view_btns, text="📍 定位到船", 
                  command=self.move_camera_to_boat).pack(side='left', expand=True, padx=5)
        ttk.Button(view_btns, text="👁️ 跟随船只", 
                  command=self.follow_boat).pack(side='left', expand=True, padx=5)
        ttk.Button(view_btns, text="🗺️ 俯视图", 
                  command=self.top_view).pack(side='left', expand=True, padx=5)
        
        # 帮助信息
        help_frame = ttk.LabelFrame(frame, text="帮助", padding=15)
        help_frame.pack(fill='x', padx=20, pady=10)
        
        help_text = """
快捷键:
  空格键 - 开始/停止驾驶
  ↑/↓  - 增加/减少推力
  ←/→  - 左转/右转
  S    - 紧急停止
  F    - 定位到船只

传感器话题:
  相机: /wamv/sensors/cameras/*/image_raw
  GPS:  /wamv/sensors/gps/gps/fix
  IMU:  /wamv/sensors/imu/imu/data
  雷达: /wamv/sensors/lidars/*/scan
        """
        help_label = ttk.Label(help_frame, text=help_text, foreground='#aaaaaa',
                              background='#2b2b2b', font=('Consolas', 9))
        help_label.pack(anchor='w')
        
        # 绑定键盘
        self.root.bind('<space>', lambda e: self.toggle_driving())
        self.root.bind('<Up>', lambda e: self.adjust_thrust(100))
        self.root.bind('<Down>', lambda e: self.adjust_thrust(-100))
        self.root.bind('<Left>', lambda e: self.turn_left())
        self.root.bind('<Right>', lambda e: self.turn_right())
        self.root.bind('s', lambda e: self.emergency_stop())
        self.root.bind('S', lambda e: self.emergency_stop())
        self.root.bind('f', lambda e: self.move_camera_to_boat())
        self.root.bind('F', lambda e: self.move_camera_to_boat())
    
    # ========== 功能函数 ==========
    
    def on_thrust_change(self, value):
        val = int(float(value))
        self.thrust_label.config(text=f"当前推力: {val}")
    
    def set_thrust(self, value):
        self.thrust_value.set(value)
        self.thrust_label.config(text=f"当前推力: {value}")
    
    def adjust_thrust(self, delta):
        new_val = max(-2000, min(2000, self.thrust_value.get() + delta))
        self.set_thrust(new_val)
    
    def turn_left(self):
        """左转 - 右推力器推力大于左"""
        self.send_thrust(-500, 1000)
        self.status_var.set("左转中...")
    
    def turn_right(self):
        """右转 - 左推力器推力大于右"""
        self.send_thrust(1000, -500)
        self.status_var.set("右转中...")
    
    def send_thrust(self, left, right):
        """发送推力命令"""
        try:
            subprocess.run([
                'gz', 'topic', '-t', '/wamv/thrusters/left/thrust',
                '-m', 'gz.msgs.Double', '-p', f'data: {left}'
            ], capture_output=True, timeout=1)
            subprocess.run([
                'gz', 'topic', '-t', '/wamv/thrusters/right/thrust',
                '-m', 'gz.msgs.Double', '-p', f'data: {right}'
            ], capture_output=True, timeout=1)
        except:
            pass
    
    def toggle_driving(self):
        if self.is_driving:
            self.stop_driving()
        else:
            self.start_driving()
    
    def start_driving(self):
        self.is_driving = True
        self.start_btn.config(text="⏸️ 停止驾驶")
        self.status_var.set("正在驾驶...")
        
        def drive_loop():
            while self.is_driving and self.running:
                thrust = self.thrust_value.get()
                self.send_thrust(thrust, thrust)
                import time
                time.sleep(0.1)
        
        self.drive_thread = threading.Thread(target=drive_loop, daemon=True)
        self.drive_thread.start()
    
    def stop_driving(self):
        self.is_driving = False
        self.start_btn.config(text="▶️ 开始驾驶")
        self.send_thrust(0, 0)
        self.status_var.set("已停止")
    
    def emergency_stop(self):
        self.is_driving = False
        self.thrust_value.set(0)
        self.start_btn.config(text="▶️ 开始驾驶")
        self.send_thrust(0, 0)
        self.thrust_label.config(text="当前推力: 0")
        self.status_var.set("⚠️ 紧急停止!")
    
    def set_wave(self, value):
        self.wave_gain.set(value)
        self.wave_label.config(text=f"当前: {value}")
        self.status_var.set(f"波浪强度设置为: {value}")
        # 注: 波浪参数通常需要重启仿真才能生效
    
    def apply_preset(self, preset):
        presets = {
            'calm': (0.3, 2.0),
            'light': (0.5, 5.0),
            'moderate': (0.8, 8.0),
            'harsh': (1.2, 12.0),
            'storm': (2.0, 18.0),
            'foggy': (0.8, 5.0),
        }
        wave, wind = presets.get(preset, (0.8, 5.0))
        self.wave_gain.set(wave)
        self.wind_speed.set(wind)
        self.wave_label.config(text=f"当前: {wave}")
        self.wind_label.config(text=f"当前: {wind} m/s")
        self.status_var.set(f"已应用预设: {preset}")
    
    def move_camera_to_boat(self):
        """移动相机到船只位置"""
        try:
            # 获取船只位置
            result = subprocess.run([
                'gz', 'topic', '-e', '-t', '/world/sydney_regatta/dynamic_pose/info', '-n', '1'
            ], capture_output=True, text=True, timeout=3)
            
            output = result.stdout
            match = re.search(r'name: "wamv".*?position \{.*?x: ([-\d.]+).*?y: ([-\d.]+)', 
                             output, re.DOTALL)
            
            if match:
                x, y = float(match.group(1)), float(match.group(2))
                
                # 移动相机
                subprocess.run([
                    'gz', 'service', '-s', '/gui/move_to/pose',
                    '--reqtype', 'gz.msgs.GUICamera',
                    '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '2000',
                    '--req', f'pose: {{position: {{x: {x-10}, y: {y}, z: 15}}, orientation: {{x: 0, y: 0.2, z: 0, w: 1}}}}'
                ], capture_output=True, timeout=3)
                
                self.pos_label.config(text=f"X: {x:.1f}  Y: {y:.1f}  Z: 0.0")
                self.status_var.set("已定位到船只")
            else:
                self.status_var.set("无法获取船只位置")
        except Exception as e:
            self.status_var.set(f"定位失败: {e}")
    
    def follow_boat(self):
        self.status_var.set("请在 Gazebo 中右键点击船只选择 Follow")
    
    def top_view(self):
        """俯视图"""
        try:
            subprocess.run([
                'gz', 'service', '-s', '/gui/move_to/pose',
                '--reqtype', 'gz.msgs.GUICamera',
                '--reptype', 'gz.msgs.Boolean',
                '--timeout', '2000',
                '--req', 'pose: {position: {x: -400, y: 150, z: 200}, orientation: {x: 0, y: 0.7, z: 0, w: 0.7}}'
            ], capture_output=True, timeout=3)
            self.status_var.set("已切换到俯视图")
        except:
            pass
    
    def start_simulation(self):
        self.status_var.set("正在启动仿真...")
        def run():
            subprocess.Popen(
                'cd ~/vrx_ws && ./zihao_env/run_env.sh',
                shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            )
        threading.Thread(target=run, daemon=True).start()
        self.status_var.set("仿真已启动")
    
    def stop_simulation(self):
        subprocess.run(['pkill', '-f', 'gz sim'], capture_output=True)
        subprocess.run(['pkill', '-f', 'ruby.*gz'], capture_output=True)
        self.status_var.set("仿真已停止")
    
    def restart_simulation(self):
        self.stop_simulation()
        import time
        time.sleep(2)
        self.start_simulation()
    
    def toggle_recording(self):
        if not self.recording:
            self.recording = True
            self.record_btn.config(text="⏹️ 停止录制")
            self.status_var.set("开始录制传感器数据...")
            
            def record():
                self.record_process = subprocess.Popen([
                    'ros2', 'bag', 'record', '-a',
                    '-o', os.path.expanduser('~/vrx_ws/zihao_env/recordings/sensor_data')
                ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            
            os.makedirs(os.path.expanduser('~/vrx_ws/zihao_env/recordings'), exist_ok=True)
            threading.Thread(target=record, daemon=True).start()
        else:
            self.recording = False
            self.record_btn.config(text="⏺️ 开始录制 (rosbag)")
            subprocess.run(['pkill', '-f', 'ros2 bag record'], capture_output=True)
            self.status_var.set("录制已停止")
    
    def refresh_sensors(self):
        self.update_sensor_data()
    
    def start_sensor_update(self):
        """启动传感器数据更新线程"""
        def update_loop():
            while self.running:
                self.update_sensor_data()
                self.update_position()
                import time
                time.sleep(2)
        
        self.update_thread = threading.Thread(target=update_loop, daemon=True)
        self.update_thread.start()
    
    def update_sensor_data(self):
        """更新传感器数据显示"""
        try:
            # GPS
            result = subprocess.run([
                'gz', 'topic', '-e', '-t', 
                '/world/sydney_regatta/model/wamv/link/wamv/gps_wamv_link/sensor/navsat/navsat',
                '-n', '1'
            ], capture_output=True, text=True, timeout=2)
            
            if result.stdout:
                self.gps_text.config(state='normal')
                self.gps_text.delete(1.0, tk.END)
                
                lat = re.search(r'latitude_deg: ([-\d.]+)', result.stdout)
                lon = re.search(r'longitude_deg: ([-\d.]+)', result.stdout)
                alt = re.search(r'altitude: ([-\d.]+)', result.stdout)
                
                if lat and lon:
                    self.gps_text.insert(tk.END, f"纬度: {float(lat.group(1)):.6f}°\n")
                    self.gps_text.insert(tk.END, f"经度: {float(lon.group(1)):.6f}°\n")
                    if alt:
                        self.gps_text.insert(tk.END, f"高度: {float(alt.group(1)):.2f} m")
                
                self.gps_text.config(state='disabled')
            
            # IMU
            result = subprocess.run([
                'gz', 'topic', '-e', '-t',
                '/world/sydney_regatta/model/wamv/link/wamv/imu_wamv_link/sensor/imu_wamv_sensor/imu',
                '-n', '1'
            ], capture_output=True, text=True, timeout=2)
            
            if result.stdout:
                self.imu_text.config(state='normal')
                self.imu_text.delete(1.0, tk.END)
                
                ang_x = re.search(r'angular_velocity \{[^}]*x: ([-\d.]+)', result.stdout)
                ang_y = re.search(r'angular_velocity \{[^}]*y: ([-\d.]+)', result.stdout)
                ang_z = re.search(r'angular_velocity \{[^}]*z: ([-\d.]+)', result.stdout)
                
                acc_x = re.search(r'linear_acceleration \{[^}]*x: ([-\d.]+)', result.stdout)
                acc_y = re.search(r'linear_acceleration \{[^}]*y: ([-\d.]+)', result.stdout)
                acc_z = re.search(r'linear_acceleration \{[^}]*z: ([-\d.]+)', result.stdout)
                
                if ang_x:
                    self.imu_text.insert(tk.END, f"角速度: x={float(ang_x.group(1)):.3f}, ")
                    self.imu_text.insert(tk.END, f"y={float(ang_y.group(1)):.3f}, ")
                    self.imu_text.insert(tk.END, f"z={float(ang_z.group(1)):.3f} rad/s\n\n")
                
                if acc_x:
                    self.imu_text.insert(tk.END, f"加速度: x={float(acc_x.group(1)):.3f}, ")
                    self.imu_text.insert(tk.END, f"y={float(acc_y.group(1)):.3f}, ")
                    self.imu_text.insert(tk.END, f"z={float(acc_z.group(1)):.3f} m/s²")
                
                self.imu_text.config(state='disabled')
                
        except Exception as e:
            pass
    
    def update_position(self):
        """更新船只位置"""
        try:
            result = subprocess.run([
                'gz', 'topic', '-e', '-t', '/world/sydney_regatta/dynamic_pose/info', '-n', '1'
            ], capture_output=True, text=True, timeout=2)
            
            if result.stdout:
                match = re.search(
                    r'name: "wamv".*?position \{.*?x: ([-\d.]+).*?y: ([-\d.]+).*?z: ([-\d.]+)',
                    result.stdout, re.DOTALL
                )
                if match:
                    x, y, z = match.groups()
                    self.pos_label.config(text=f"X: {float(x):.1f}  Y: {float(y):.1f}  Z: {float(z):.2f}")
        except:
            pass
    
    def on_closing(self):
        self.running = False
        self.is_driving = False
        self.root.destroy()


def main():
    root = tk.Tk()
    app = VRXControlPanel(root)
    root.mainloop()


if __name__ == "__main__":
    main()
