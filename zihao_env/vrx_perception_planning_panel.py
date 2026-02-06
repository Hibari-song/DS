#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX 感知与规划 - 增强版控制面板
集成: 环境控制、航点任务、传感器录制、算法评估
"""

import tkinter as tk
from tkinter import ttk, scrolledtext, filedialog, messagebox
import subprocess
import threading
import signal
import os
import json
from datetime import datetime


class VRXPerceptionPlanningPanel:
    """VRX 感知与规划验证控制面板"""
    
    def __init__(self, root):
        self.root = root
        self.root.title("🚤 VRX 感知与规划验证平台 v2.0")
        self.root.geometry("1200x800")
        
        # 进程管理
        self.processes = {
            'gazebo': None,
            'waypoint': None,
            'record': None,
            'evaluation': None
        }
        
        # 配置路径
        self.base_dir = os.path.expanduser('~/vrx_ws/zihao_env')
        self.config_dir = f"{self.base_dir}/configs"
        self.script_dir = f"{self.base_dir}/scripts"
        self.results_dir = f"{self.base_dir}/results"
        
        os.makedirs(self.results_dir, exist_ok=True)
        
        # 状态变量
        self.recording = False
        self.mission_active = False
        
        self._create_gui()
        self._bind_events()
    
    def _create_gui(self):
        """创建GUI界面"""
        # 创建主笔记本
        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill='both', expand=True, padx=5, pady=5)
        
        # 创建各个标签页
        self._create_environment_tab()
        self._create_mission_tab()
        self._create_sensor_tab()
        self._create_evaluation_tab()
        self._create_log_tab()
    
    def _create_environment_tab(self):
        """环境控制标签页"""
        env_frame = ttk.Frame(self.notebook)
        self.notebook.add(env_frame, text='🌊 环境控制')
        
        # 场景选择
        scene_frame = ttk.LabelFrame(env_frame, text="场景配置", padding=10)
        scene_frame.pack(fill='x', padx=10, pady=5)
        
        ttk.Label(scene_frame, text="世界文件:").grid(row=0, column=0, sticky='w')
        self.world_var = tk.StringVar(value="perception_planning_scenario.sdf")
        world_combo = ttk.Combobox(scene_frame, textvariable=self.world_var, width=40)
        world_combo['values'] = [
            'perception_planning_scenario.sdf',
            'sydney_regatta_wavy_foggy.sdf',
            'sydney_regatta.sdf'
        ]
        world_combo.grid(row=0, column=1, padx=5)
        
        # 天气设置
        weather_frame = ttk.LabelFrame(env_frame, text="天气参数", padding=10)
        weather_frame.pack(fill='x', padx=10, pady=5)
        
        ttk.Label(weather_frame, text="能见度 (m):").grid(row=0, column=0, sticky='w')
        self.visibility_var = tk.DoubleVar(value=100)
        ttk.Scale(weather_frame, from_=10, to=1000, variable=self.visibility_var, 
                 orient='horizontal', length=200).grid(row=0, column=1)
        self.visibility_label = ttk.Label(weather_frame, text="100 m")
        self.visibility_label.grid(row=0, column=2)
        
        ttk.Label(weather_frame, text="波浪强度:").grid(row=1, column=0, sticky='w')
        self.wave_var = tk.DoubleVar(value=0.6)
        ttk.Scale(weather_frame, from_=0, to=1.0, variable=self.wave_var,
                 orient='horizontal', length=200).grid(row=1, column=1)
        self.wave_label = ttk.Label(weather_frame, text="0.6")
        self.wave_label.grid(row=1, column=2)
        
        ttk.Label(weather_frame, text="风速 (m/s):").grid(row=2, column=0, sticky='w')
        self.wind_var = tk.DoubleVar(value=6)
        ttk.Scale(weather_frame, from_=0, to=20, variable=self.wind_var,
                 orient='horizontal', length=200).grid(row=2, column=1)
        self.wind_label = ttk.Label(weather_frame, text="6 m/s")
        self.wind_label.grid(row=2, column=2)
        
        # 控制按钮
        ctrl_frame = ttk.Frame(env_frame)
        ctrl_frame.pack(fill='x', padx=10, pady=10)
        
        ttk.Button(ctrl_frame, text="▶ 启动仿真", 
                  command=self.start_simulation, width=15).pack(side='left', padx=5)
        ttk.Button(ctrl_frame, text="⏹ 停止仿真",
                  command=self.stop_simulation, width=15).pack(side='left', padx=5)
        ttk.Button(ctrl_frame, text="🔄 重置环境",
                  command=self.reset_environment, width=15).pack(side='left', padx=5)
        
        # 状态显示
        status_frame = ttk.LabelFrame(env_frame, text="仿真状态", padding=10)
        status_frame.pack(fill='both', expand=True, padx=10, pady=5)
        
        self.sim_status = tk.StringVar(value="未启动")
        ttk.Label(status_frame, textvariable=self.sim_status, 
                 font=('Arial', 14, 'bold')).pack()
        
        self.env_log = scrolledtext.ScrolledText(status_frame, height=10)
        self.env_log.pack(fill='both', expand=True, pady=5)
    
    def _create_mission_tab(self):
        """航点任务标签页"""
        mission_frame = ttk.Frame(self.notebook)
        self.notebook.add(mission_frame, text='🎯 航点任务')
        
        # 航点列表
        wp_frame = ttk.LabelFrame(mission_frame, text="航点设置", padding=10)
        wp_frame.pack(fill='both', expand=True, padx=10, pady=5)
        
        # 航点树形视图
        columns = ('id', 'x', 'y', 'radius', 'status')
        self.waypoint_tree = ttk.Treeview(wp_frame, columns=columns, show='headings', height=8)
        self.waypoint_tree.heading('id', text='ID')
        self.waypoint_tree.heading('x', text='X (m)')
        self.waypoint_tree.heading('y', text='Y (m)')
        self.waypoint_tree.heading('radius', text='到达半径')
        self.waypoint_tree.heading('status', text='状态')
        
        self.waypoint_tree.column('id', width=50)
        self.waypoint_tree.column('x', width=100)
        self.waypoint_tree.column('y', width=100)
        self.waypoint_tree.column('radius', width=80)
        self.waypoint_tree.column('status', width=100)
        
        self.waypoint_tree.pack(fill='both', expand=True)
        
        # 默认航点
        default_waypoints = [
            ('1', '-500', '163', '5', '待到达'),
            ('2', '-480', '163', '5', '待到达'),
            ('3', '-460', '163', '5', '待到达'),
            ('4', '-440', '163', '5', '待到达'),
            ('5', '-420', '162', '5', '待到达'),
            ('6', '-400', '162', '5', '待到达'),
            ('7', '-360', '163', '5', '目标点'),
        ]
        for wp in default_waypoints:
            self.waypoint_tree.insert('', 'end', values=wp)
        
        # 航点编辑
        edit_frame = ttk.Frame(wp_frame)
        edit_frame.pack(fill='x', pady=5)
        
        ttk.Label(edit_frame, text="X:").pack(side='left')
        self.wp_x = ttk.Entry(edit_frame, width=10)
        self.wp_x.pack(side='left', padx=2)
        
        ttk.Label(edit_frame, text="Y:").pack(side='left')
        self.wp_y = ttk.Entry(edit_frame, width=10)
        self.wp_y.pack(side='left', padx=2)
        
        ttk.Button(edit_frame, text="➕ 添加", command=self.add_waypoint).pack(side='left', padx=5)
        ttk.Button(edit_frame, text="➖ 删除", command=self.delete_waypoint).pack(side='left', padx=5)
        ttk.Button(edit_frame, text="🔄 加载默认", command=self.load_default_waypoints).pack(side='left', padx=5)
        
        # 任务控制
        task_frame = ttk.LabelFrame(mission_frame, text="任务控制", padding=10)
        task_frame.pack(fill='x', padx=10, pady=5)
        
        self.mission_status_var = tk.StringVar(value="任务未开始")
        ttk.Label(task_frame, textvariable=self.mission_status_var,
                 font=('Arial', 12)).pack()
        
        btn_frame = ttk.Frame(task_frame)
        btn_frame.pack(pady=10)
        
        ttk.Button(btn_frame, text="▶ 开始任务", 
                  command=self.start_mission, width=12).pack(side='left', padx=5)
        ttk.Button(btn_frame, text="⏸ 暂停",
                  command=self.pause_mission, width=12).pack(side='left', padx=5)
        ttk.Button(btn_frame, text="⏹ 停止",
                  command=self.stop_mission, width=12).pack(side='left', padx=5)
        
        # 任务进度
        ttk.Label(task_frame, text="任务进度:").pack(anchor='w')
        self.mission_progress = ttk.Progressbar(task_frame, length=400, mode='determinate')
        self.mission_progress.pack(fill='x', pady=5)
    
    def _create_sensor_tab(self):
        """传感器标签页"""
        sensor_frame = ttk.Frame(self.notebook)
        self.notebook.add(sensor_frame, text='📡 传感器')
        
        # 传感器状态
        status_frame = ttk.LabelFrame(sensor_frame, text="传感器状态", padding=10)
        status_frame.pack(fill='x', padx=10, pady=5)
        
        sensors = [
            ('前左相机', '/wamv/sensors/cameras/front_left_camera/image'),
            ('前右相机', '/wamv/sensors/cameras/front_right_camera/image'),
            ('LiDAR', '/wamv/sensors/lidars/lidar_wamv/scan/points'),
            ('GPS', '/wamv/sensors/gps/gps/fix'),
            ('IMU', '/wamv/sensors/imu/imu/imu'),
        ]
        
        self.sensor_status = {}
        for i, (name, topic) in enumerate(sensors):
            frame = ttk.Frame(status_frame)
            frame.pack(fill='x', pady=2)
            
            status_label = ttk.Label(frame, text="⚪", width=3)
            status_label.pack(side='left')
            ttk.Label(frame, text=f"{name}:", width=12).pack(side='left')
            ttk.Label(frame, text=topic, foreground='gray').pack(side='left')
            
            self.sensor_status[name] = status_label
        
        # 数据录制
        record_frame = ttk.LabelFrame(sensor_frame, text="数据录制", padding=10)
        record_frame.pack(fill='x', padx=10, pady=5)
        
        # 录制模式
        ttk.Label(record_frame, text="录制模式:").grid(row=0, column=0, sticky='w')
        self.record_mode = tk.StringVar(value="all")
        modes = [('全部传感器', 'all'), ('仅相机', 'camera'), 
                ('仅LiDAR', 'lidar'), ('仅导航', 'nav'), ('精简模式', 'minimal')]
        for i, (text, val) in enumerate(modes):
            ttk.Radiobutton(record_frame, text=text, variable=self.record_mode, 
                          value=val).grid(row=0, column=i+1, padx=5)
        
        # 录制时长
        ttk.Label(record_frame, text="录制时长 (秒):").grid(row=1, column=0, sticky='w', pady=5)
        self.record_duration = ttk.Entry(record_frame, width=10)
        self.record_duration.insert(0, "300")
        self.record_duration.grid(row=1, column=1, sticky='w')
        
        # 录制控制
        rec_btn_frame = ttk.Frame(record_frame)
        rec_btn_frame.grid(row=2, column=0, columnspan=6, pady=10)
        
        self.record_btn = ttk.Button(rec_btn_frame, text="⏺ 开始录制", 
                                    command=self.toggle_recording, width=15)
        self.record_btn.pack(side='left', padx=5)
        
        ttk.Button(rec_btn_frame, text="📁 打开录制目录",
                  command=self.open_record_dir, width=15).pack(side='left', padx=5)
        
        # 录制状态
        self.record_status = tk.StringVar(value="未录制")
        ttk.Label(record_frame, textvariable=self.record_status,
                 font=('Arial', 11)).grid(row=3, column=0, columnspan=6)
        
        # 传感器数据预览
        preview_frame = ttk.LabelFrame(sensor_frame, text="传感器数据预览", padding=10)
        preview_frame.pack(fill='both', expand=True, padx=10, pady=5)
        
        self.sensor_data = scrolledtext.ScrolledText(preview_frame, height=15)
        self.sensor_data.pack(fill='both', expand=True)
        
        ttk.Button(preview_frame, text="🔄 刷新数据", 
                  command=self.refresh_sensor_data).pack(pady=5)
    
    def _create_evaluation_tab(self):
        """评估标签页"""
        eval_frame = ttk.Frame(self.notebook)
        self.notebook.add(eval_frame, text='📊 算法评估')
        
        # 数据选择
        data_frame = ttk.LabelFrame(eval_frame, text="数据选择", padding=10)
        data_frame.pack(fill='x', padx=10, pady=5)
        
        ttk.Label(data_frame, text="轨迹数据:").grid(row=0, column=0, sticky='w')
        self.traj_file = ttk.Entry(data_frame, width=50)
        self.traj_file.grid(row=0, column=1, padx=5)
        ttk.Button(data_frame, text="浏览...", 
                  command=lambda: self.browse_file(self.traj_file)).grid(row=0, column=2)
        
        ttk.Label(data_frame, text="真值数据:").grid(row=1, column=0, sticky='w', pady=5)
        self.gt_file = ttk.Entry(data_frame, width=50)
        self.gt_file.grid(row=1, column=1, padx=5)
        ttk.Button(data_frame, text="浏览...",
                  command=lambda: self.browse_file(self.gt_file)).grid(row=1, column=2)
        
        # 评估选项
        option_frame = ttk.LabelFrame(eval_frame, text="评估选项", padding=10)
        option_frame.pack(fill='x', padx=10, pady=5)
        
        self.eval_localization = tk.BooleanVar(value=True)
        self.eval_planning = tk.BooleanVar(value=True)
        self.eval_perception = tk.BooleanVar(value=True)
        self.eval_timing = tk.BooleanVar(value=True)
        
        ttk.Checkbutton(option_frame, text="定位精度评估", 
                       variable=self.eval_localization).pack(side='left', padx=10)
        ttk.Checkbutton(option_frame, text="规划性能评估",
                       variable=self.eval_planning).pack(side='left', padx=10)
        ttk.Checkbutton(option_frame, text="感知性能评估",
                       variable=self.eval_perception).pack(side='left', padx=10)
        ttk.Checkbutton(option_frame, text="时间效率评估",
                       variable=self.eval_timing).pack(side='left', padx=10)
        
        # 控制按钮
        ctrl_frame = ttk.Frame(eval_frame)
        ctrl_frame.pack(fill='x', padx=10, pady=10)
        
        ttk.Button(ctrl_frame, text="🔍 运行评估", 
                  command=self.run_evaluation, width=15).pack(side='left', padx=5)
        ttk.Button(ctrl_frame, text="📄 生成报告",
                  command=self.generate_report, width=15).pack(side='left', padx=5)
        ttk.Button(ctrl_frame, text="📊 绘制图表",
                  command=self.plot_results, width=15).pack(side='left', padx=5)
        ttk.Button(ctrl_frame, text="📁 打开结果目录",
                  command=self.open_results_dir, width=15).pack(side='left', padx=5)
        
        # 评估结果
        result_frame = ttk.LabelFrame(eval_frame, text="评估结果", padding=10)
        result_frame.pack(fill='both', expand=True, padx=10, pady=5)
        
        self.eval_result = scrolledtext.ScrolledText(result_frame, height=20)
        self.eval_result.pack(fill='both', expand=True)
    
    def _create_log_tab(self):
        """日志标签页"""
        log_frame = ttk.Frame(self.notebook)
        self.notebook.add(log_frame, text='📝 日志')
        
        self.main_log = scrolledtext.ScrolledText(log_frame, height=30)
        self.main_log.pack(fill='both', expand=True, padx=10, pady=10)
        
        btn_frame = ttk.Frame(log_frame)
        btn_frame.pack(fill='x', padx=10, pady=5)
        
        ttk.Button(btn_frame, text="清空日志", 
                  command=lambda: self.main_log.delete(1.0, tk.END)).pack(side='left')
        ttk.Button(btn_frame, text="保存日志",
                  command=self.save_log).pack(side='left', padx=5)
    
    def _bind_events(self):
        """绑定事件"""
        self.visibility_var.trace('w', lambda *_: self.visibility_label.config(
            text=f"{self.visibility_var.get():.0f} m"))
        self.wave_var.trace('w', lambda *_: self.wave_label.config(
            text=f"{self.wave_var.get():.2f}"))
        self.wind_var.trace('w', lambda *_: self.wind_label.config(
            text=f"{self.wind_var.get():.1f} m/s"))
        
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
    
    def log(self, message):
        """添加日志"""
        timestamp = datetime.now().strftime('%H:%M:%S')
        self.main_log.insert(tk.END, f"[{timestamp}] {message}\n")
        self.main_log.see(tk.END)
        print(f"[{timestamp}] {message}")
    
    def run_command(self, cmd, callback=None):
        """在后台运行命令"""
        def run():
            try:
                result = subprocess.run(cmd, shell=True, capture_output=True, text=True)
                if callback:
                    self.root.after(0, lambda: callback(result))
            except Exception as e:
                self.log(f"命令执行错误: {e}")
        
        threading.Thread(target=run, daemon=True).start()
    
    # === 环境控制 ===
    def start_simulation(self):
        """启动仿真"""
        world_file = f"{self.config_dir}/{self.world_var.get()}"
        
        if not os.path.exists(world_file):
            self.log(f"❌ 世界文件不存在: {world_file}")
            messagebox.showerror("错误", f"世界文件不存在:\n{world_file}")
            return
        
        self.log(f"🚀 启动仿真: {self.world_var.get()}")
        self.sim_status.set("正在启动...")
        
        cmd = f"cd ~/vrx_ws && source install/setup.bash && gz sim -r {world_file}"
        self.processes['gazebo'] = subprocess.Popen(
            ['bash', '-c', cmd],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE
        )
        
        self.root.after(3000, lambda: self.sim_status.set("运行中"))
        self.env_log.insert(tk.END, f"启动命令: gz sim -r {world_file}\n")
    
    def stop_simulation(self):
        """停止仿真"""
        self.log("⏹ 停止仿真")
        self.run_command("pkill -f 'gz sim'")
        self.sim_status.set("已停止")
    
    def reset_environment(self):
        """重置环境"""
        self.log("🔄 重置环境")
        self.stop_simulation()
        self.root.after(2000, self.start_simulation)
    
    # === 航点任务 ===
    def add_waypoint(self):
        """添加航点"""
        try:
            x = self.wp_x.get()
            y = self.wp_y.get()
            if x and y:
                count = len(self.waypoint_tree.get_children()) + 1
                self.waypoint_tree.insert('', 'end', values=(count, x, y, '5', '待到达'))
                self.wp_x.delete(0, tk.END)
                self.wp_y.delete(0, tk.END)
                self.log(f"➕ 添加航点 ({x}, {y})")
        except Exception as e:
            self.log(f"添加航点失败: {e}")
    
    def delete_waypoint(self):
        """删除选中航点"""
        selected = self.waypoint_tree.selection()
        if selected:
            self.waypoint_tree.delete(selected)
            self.log("➖ 删除航点")
    
    def load_default_waypoints(self):
        """加载默认航点"""
        for item in self.waypoint_tree.get_children():
            self.waypoint_tree.delete(item)
        
        default_waypoints = [
            ('1', '-500', '163', '5', '待到达'),
            ('2', '-480', '163', '5', '待到达'),
            ('3', '-460', '163', '5', '待到达'),
            ('4', '-440', '163', '5', '待到达'),
            ('5', '-420', '162', '5', '待到达'),
            ('6', '-400', '162', '5', '待到达'),
            ('7', '-360', '163', '5', '目标点'),
        ]
        for wp in default_waypoints:
            self.waypoint_tree.insert('', 'end', values=wp)
        
        self.log("🔄 已加载默认航点")
    
    def start_mission(self):
        """开始任务"""
        self.log("▶ 开始航点任务")
        self.mission_status_var.set("任务执行中...")
        self.mission_active = True
        
        # 启动航点管理器
        cmd = f"cd ~/vrx_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && python3 {self.script_dir}/waypoint_manager.py"
        self.processes['waypoint'] = subprocess.Popen(
            ['bash', '-c', cmd],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE
        )
    
    def pause_mission(self):
        """暂停任务"""
        self.log("⏸ 暂停任务")
        self.mission_status_var.set("任务已暂停")
    
    def stop_mission(self):
        """停止任务"""
        self.log("⏹ 停止任务")
        if self.processes['waypoint']:
            self.processes['waypoint'].terminate()
        self.mission_status_var.set("任务已停止")
        self.mission_active = False
    
    # === 传感器 ===
    def refresh_sensor_data(self):
        """刷新传感器数据"""
        self.log("🔄 刷新传感器数据")
        self.sensor_data.delete(1.0, tk.END)
        
        # 检查各传感器
        sensors = {
            'GPS': '/wamv/sensors/gps/gps/fix',
            'IMU': '/wamv/sensors/imu/imu/imu'
        }
        
        for name, topic in sensors.items():
            cmd = f"gz topic -e -n 1 -t {topic} 2>/dev/null | head -20"
            self.run_command(cmd, lambda r, n=name: self._update_sensor_data(n, r))
    
    def _update_sensor_data(self, name, result):
        """更新传感器数据显示"""
        self.sensor_data.insert(tk.END, f"\n=== {name} ===\n")
        if result.stdout:
            self.sensor_data.insert(tk.END, result.stdout[:500])
            if name in self.sensor_status:
                self.sensor_status[name].config(text="🟢")
        else:
            self.sensor_data.insert(tk.END, "无数据\n")
            if name in self.sensor_status:
                self.sensor_status[name].config(text="🔴")
    
    def toggle_recording(self):
        """切换录制状态"""
        if self.recording:
            self.stop_recording()
        else:
            self.start_recording()
    
    def start_recording(self):
        """开始录制"""
        mode = self.record_mode.get()
        duration = self.record_duration.get()
        
        self.log(f"⏺ 开始录制 (模式: {mode}, 时长: {duration}s)")
        self.recording = True
        self.record_btn.config(text="⏹ 停止录制")
        self.record_status.set("录制中...")
        
        cmd = f"bash {self.script_dir}/record_sensors.sh -m {mode} -d {duration}"
        self.processes['record'] = subprocess.Popen(
            ['bash', '-c', cmd],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE
        )
    
    def stop_recording(self):
        """停止录制"""
        self.log("⏹ 停止录制")
        self.recording = False
        self.record_btn.config(text="⏺ 开始录制")
        self.record_status.set("录制已停止")
        
        if self.processes['record']:
            self.processes['record'].terminate()
    
    def open_record_dir(self):
        """打开录制目录"""
        record_dir = os.path.expanduser('~/vrx_ws/zihao_env/recordings')
        os.makedirs(record_dir, exist_ok=True)
        subprocess.run(['xdg-open', record_dir])
    
    # === 评估 ===
    def browse_file(self, entry):
        """浏览文件"""
        filename = filedialog.askopenfilename(
            initialdir=self.results_dir,
            filetypes=[('JSON文件', '*.json'), ('所有文件', '*.*')]
        )
        if filename:
            entry.delete(0, tk.END)
            entry.insert(0, filename)
    
    def run_evaluation(self):
        """运行评估"""
        self.log("🔍 运行算法评估")
        self.eval_result.delete(1.0, tk.END)
        self.eval_result.insert(tk.END, "正在评估...\n\n")
        
        # 运行评估脚本
        cmd = f"cd {self.script_dir} && python3 evaluate_algorithm.py"
        self.run_command(cmd, self._on_evaluation_complete)
    
    def _on_evaluation_complete(self, result):
        """评估完成回调"""
        self.eval_result.delete(1.0, tk.END)
        if result.stdout:
            self.eval_result.insert(tk.END, result.stdout)
        if result.stderr:
            self.eval_result.insert(tk.END, f"\n错误:\n{result.stderr}")
        self.log("✅ 评估完成")
    
    def generate_report(self):
        """生成报告"""
        self.log("📄 生成评估报告")
        messagebox.showinfo("提示", "报告已生成，请查看 results 目录")
    
    def plot_results(self):
        """绘制结果图表"""
        self.log("📊 绘制结果图表")
        # 找最新的图表文件
        import glob
        pngs = glob.glob(f"{self.results_dir}/*.png")
        if pngs:
            latest = max(pngs, key=os.path.getctime)
            subprocess.run(['xdg-open', latest])
        else:
            messagebox.showinfo("提示", "没有找到图表文件，请先运行评估")
    
    def open_results_dir(self):
        """打开结果目录"""
        subprocess.run(['xdg-open', self.results_dir])
    
    def save_log(self):
        """保存日志"""
        filename = filedialog.asksaveasfilename(
            defaultextension='.txt',
            filetypes=[('文本文件', '*.txt')]
        )
        if filename:
            with open(filename, 'w') as f:
                f.write(self.main_log.get(1.0, tk.END))
            self.log(f"日志已保存: {filename}")
    
    def on_close(self):
        """关闭窗口"""
        # 清理进程
        for name, proc in self.processes.items():
            if proc:
                proc.terminate()
        self.root.destroy()


def main():
    root = tk.Tk()
    app = VRXPerceptionPlanningPanel(root)
    root.mainloop()


if __name__ == '__main__':
    main()
