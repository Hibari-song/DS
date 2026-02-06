#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX 综合任务面板
整合所有PDCA迭代功能：目标生成、跟踪、风险评估、数据记录、分析评估
"""

import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext
import subprocess
import threading
import json
import os
import signal
import time
from datetime import datetime
from pathlib import Path

class VRXTaskPanel:
    def __init__(self, root):
        self.root = root
        self.root.title("🎯 VRX 多传感器融合验证平台 - 任务面板")
        self.root.geometry("1200x800")
        self.root.configure(bg='#1a1a2e')
        
        # 路径配置
        self.base_path = Path(os.path.expanduser("~/vrx_ws/zihao_env"))
        self.scripts_path = self.base_path / "scripts"
        self.configs_path = self.base_path / "configs"
        self.results_path = self.base_path / "results"
        self.outputs_path = self.base_path / "outputs"
        
        # 进程管理
        self.processes = {}
        self.running = True
        
        # PDCA状态
        self.pdca_status = {
            'A': {'name': '目标生成 (spawn_targets)', 'status': 'idle', 'icon': '🎯'},
            'B': {'name': '真值发布 (gt_publisher)', 'status': 'idle', 'icon': '📡'},
            'C': {'name': '传感器退化 (sensor_degradation)', 'status': 'idle', 'icon': '📉'},
            'D': {'name': '数据记录 (data_logger)', 'status': 'idle', 'icon': '💾'},
            'E': {'name': '风险网格 (risk_grid)', 'status': 'idle', 'icon': '⚠️'},
            'F': {'name': '目标跟踪 (target_tracker)', 'status': 'idle', 'icon': '🔍'},
            'G': {'name': '分析评估 (analyze_episode)', 'status': 'idle', 'icon': '📊'},
        }
        
        # 任务队列
        self.task_queue = []
        self.current_task = None
        self.iteration_count = tk.IntVar(value=0)
        self.total_iterations = tk.IntVar(value=10)
        
        # 统计数据
        self.stats = {
            'targets_spawned': 0,
            'tracks_active': 0,
            'data_logged': 0,
            'iterations_complete': 0,
        }
        
        # 创建界面
        self.setup_styles()
        self.create_widgets()
        
        # 启动状态更新
        self.start_status_update()
        
        # 绑定关闭
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)
    
    def setup_styles(self):
        style = ttk.Style()
        style.theme_use('clam')
        
        # 深色主题
        style.configure('Dark.TFrame', background='#1a1a2e')
        style.configure('Card.TFrame', background='#16213e')
        style.configure('Title.TLabel', font=('Arial', 16, 'bold'), 
                       background='#1a1a2e', foreground='#e94560')
        style.configure('Header.TLabel', font=('Arial', 12, 'bold'), 
                       background='#16213e', foreground='#00fff5')
        style.configure('Info.TLabel', font=('Consolas', 10), 
                       background='#16213e', foreground='#ffffff')
        style.configure('Status.TLabel', font=('Consolas', 9), 
                       background='#0f3460', foreground='#00ff00')
        
        # 按钮样式
        style.configure('Start.TButton', font=('Arial', 11, 'bold'), 
                       background='#00ff00', foreground='black')
        style.configure('Stop.TButton', font=('Arial', 11, 'bold'),
                       background='#ff0000', foreground='white')
        style.configure('Action.TButton', font=('Arial', 10))
        
        # 进度条
        style.configure('green.Horizontal.TProgressbar', 
                       troughcolor='#16213e', background='#00ff00')
        
        # LabelFrame
        style.configure('Card.TLabelframe', background='#16213e')
        style.configure('Card.TLabelframe.Label', background='#16213e', 
                       foreground='#00fff5', font=('Arial', 11, 'bold'))
    
    def create_widgets(self):
        # 顶部标题栏
        self.create_header()
        
        # 主内容区
        main_frame = ttk.Frame(self.root, style='Dark.TFrame')
        main_frame.pack(fill='both', expand=True, padx=10, pady=5)
        
        # 左侧：PDCA模块状态
        left_frame = ttk.Frame(main_frame, style='Dark.TFrame')
        left_frame.pack(side='left', fill='both', expand=True, padx=5)
        
        self.create_pdca_panel(left_frame)
        self.create_quick_actions(left_frame)
        
        # 右侧：任务控制和日志
        right_frame = ttk.Frame(main_frame, style='Dark.TFrame')
        right_frame.pack(side='right', fill='both', expand=True, padx=5)
        
        self.create_task_control(right_frame)
        self.create_log_panel(right_frame)
        
        # 底部状态栏
        self.create_status_bar()
    
    def create_header(self):
        header = ttk.Frame(self.root, style='Dark.TFrame')
        header.pack(fill='x', padx=10, pady=10)
        
        # 标题
        title = ttk.Label(header, 
                         text="🚢 VRX 多传感器融合验证平台",
                         style='Title.TLabel')
        title.pack(side='left')
        
        # 统计信息
        stats_frame = ttk.Frame(header, style='Dark.TFrame')
        stats_frame.pack(side='right')
        
        self.stats_labels = {}
        stats_info = [
            ('targets', '🎯 目标: 0'),
            ('tracks', '📍 跟踪: 0'),
            ('iterations', '🔄 迭代: 0'),
        ]
        
        for key, text in stats_info:
            lbl = ttk.Label(stats_frame, text=text, style='Info.TLabel')
            lbl.pack(side='left', padx=10)
            self.stats_labels[key] = lbl
    
    def create_pdca_panel(self, parent):
        """PDCA模块状态面板"""
        frame = ttk.LabelFrame(parent, text="📋 PDCA 模块状态", 
                              style='Card.TLabelframe', padding=10)
        frame.pack(fill='x', pady=5)
        
        self.pdca_indicators = {}
        
        for key, info in self.pdca_status.items():
            row = ttk.Frame(frame, style='Card.TFrame')
            row.pack(fill='x', pady=2)
            
            # 状态指示灯
            indicator = tk.Canvas(row, width=20, height=20, 
                                 bg='#16213e', highlightthickness=0)
            indicator.pack(side='left', padx=5)
            indicator.create_oval(2, 2, 18, 18, fill='gray', outline='white', tags='light')
            self.pdca_indicators[key] = indicator
            
            # 模块名称
            ttk.Label(row, text=f"{info['icon']} {key}: {info['name']}", 
                     style='Info.TLabel', width=40).pack(side='left')
            
            # 控制按钮
            btn_frame = ttk.Frame(row, style='Card.TFrame')
            btn_frame.pack(side='right')
            
            start_btn = ttk.Button(btn_frame, text="▶", width=3,
                                  command=lambda k=key: self.start_module(k))
            start_btn.pack(side='left', padx=2)
            
            stop_btn = ttk.Button(btn_frame, text="■", width=3,
                                 command=lambda k=key: self.stop_module(k))
            stop_btn.pack(side='left', padx=2)
    
    def create_quick_actions(self, parent):
        """快捷操作面板"""
        frame = ttk.LabelFrame(parent, text="⚡ 快捷操作", 
                              style='Card.TLabelframe', padding=10)
        frame.pack(fill='x', pady=5)
        
        # 第一行：主要操作
        row1 = ttk.Frame(frame, style='Card.TFrame')
        row1.pack(fill='x', pady=5)
        
        ttk.Button(row1, text="🚀 启动完整流程", 
                  command=self.start_full_pipeline,
                  style='Start.TButton').pack(side='left', padx=5, fill='x', expand=True)
        
        ttk.Button(row1, text="⏹️ 停止所有", 
                  command=self.stop_all,
                  style='Stop.TButton').pack(side='left', padx=5, fill='x', expand=True)
        
        # 第二行：单独操作
        row2 = ttk.Frame(frame, style='Card.TFrame')
        row2.pack(fill='x', pady=5)
        
        ttk.Button(row2, text="🎯 生成目标", 
                  command=lambda: self.start_module('A')).pack(side='left', padx=3, fill='x', expand=True)
        
        ttk.Button(row2, text="🔍 启动跟踪", 
                  command=lambda: self.start_module('F')).pack(side='left', padx=3, fill='x', expand=True)
        
        ttk.Button(row2, text="👁️ 可视化", 
                  command=self.start_visualizer).pack(side='left', padx=3, fill='x', expand=True)
        
        # 第三行：分析操作
        row3 = ttk.Frame(frame, style='Card.TFrame')
        row3.pack(fill='x', pady=5)
        
        ttk.Button(row3, text="📊 分析结果", 
                  command=self.analyze_results).pack(side='left', padx=3, fill='x', expand=True)
        
        ttk.Button(row3, text="📁 打开结果目录", 
                  command=self.open_results_folder).pack(side='left', padx=3, fill='x', expand=True)
        
        ttk.Button(row3, text="🔄 重置环境", 
                  command=self.reset_environment).pack(side='left', padx=3, fill='x', expand=True)
    
    def create_task_control(self, parent):
        """任务控制面板"""
        frame = ttk.LabelFrame(parent, text="🎮 迭代控制", 
                              style='Card.TLabelframe', padding=10)
        frame.pack(fill='x', pady=5)
        
        # 迭代设置
        settings_frame = ttk.Frame(frame, style='Card.TFrame')
        settings_frame.pack(fill='x', pady=5)
        
        ttk.Label(settings_frame, text="迭代次数:", style='Info.TLabel').pack(side='left')
        
        iter_spin = ttk.Spinbox(settings_frame, from_=1, to=100, width=5,
                               textvariable=self.total_iterations)
        iter_spin.pack(side='left', padx=10)
        
        ttk.Label(settings_frame, text="目标数量:", style='Info.TLabel').pack(side='left', padx=(20,0))
        
        self.target_count = tk.IntVar(value=5)
        target_spin = ttk.Spinbox(settings_frame, from_=1, to=20, width=5,
                                 textvariable=self.target_count)
        target_spin.pack(side='left', padx=10)
        
        # 进度显示
        progress_frame = ttk.Frame(frame, style='Card.TFrame')
        progress_frame.pack(fill='x', pady=10)
        
        ttk.Label(progress_frame, text="当前进度:", style='Info.TLabel').pack(side='left')
        
        self.progress_var = tk.DoubleVar(value=0)
        self.progress_bar = ttk.Progressbar(progress_frame, variable=self.progress_var,
                                           maximum=100, length=300,
                                           style='green.Horizontal.TProgressbar')
        self.progress_bar.pack(side='left', padx=10, fill='x', expand=True)
        
        self.progress_label = ttk.Label(progress_frame, text="0/10", style='Info.TLabel')
        self.progress_label.pack(side='left', padx=5)
        
        # 当前任务显示
        task_frame = ttk.Frame(frame, style='Card.TFrame')
        task_frame.pack(fill='x', pady=5)
        
        ttk.Label(task_frame, text="当前任务:", style='Info.TLabel').pack(side='left')
        self.current_task_label = ttk.Label(task_frame, text="等待开始...", 
                                           style='Status.TLabel')
        self.current_task_label.pack(side='left', padx=10)
        
        # 控制按钮
        ctrl_frame = ttk.Frame(frame, style='Card.TFrame')
        ctrl_frame.pack(fill='x', pady=10)
        
        self.start_iter_btn = ttk.Button(ctrl_frame, text="▶️ 开始迭代", 
                                        command=self.start_iterations,
                                        style='Start.TButton')
        self.start_iter_btn.pack(side='left', padx=5, fill='x', expand=True)
        
        self.pause_btn = ttk.Button(ctrl_frame, text="⏸️ 暂停", 
                                   command=self.pause_iterations)
        self.pause_btn.pack(side='left', padx=5, fill='x', expand=True)
        
        self.stop_iter_btn = ttk.Button(ctrl_frame, text="⏹️ 停止", 
                                       command=self.stop_iterations,
                                       style='Stop.TButton')
        self.stop_iter_btn.pack(side='left', padx=5, fill='x', expand=True)
    
    def create_log_panel(self, parent):
        """日志面板"""
        frame = ttk.LabelFrame(parent, text="📜 运行日志", 
                              style='Card.TLabelframe', padding=10)
        frame.pack(fill='both', expand=True, pady=5)
        
        self.log_text = scrolledtext.ScrolledText(frame, height=20, 
                                                  bg='#0f0f23', fg='#00ff00',
                                                  font=('Consolas', 9),
                                                  insertbackground='white')
        self.log_text.pack(fill='both', expand=True)
        
        # 日志控制
        log_ctrl = ttk.Frame(frame, style='Card.TFrame')
        log_ctrl.pack(fill='x', pady=5)
        
        ttk.Button(log_ctrl, text="清除日志", 
                  command=self.clear_log).pack(side='left', padx=5)
        ttk.Button(log_ctrl, text="保存日志", 
                  command=self.save_log).pack(side='left', padx=5)
        ttk.Button(log_ctrl, text="查看ROS话题", 
                  command=self.show_ros_topics).pack(side='left', padx=5)
    
    def create_status_bar(self):
        """状态栏"""
        status_frame = ttk.Frame(self.root, style='Dark.TFrame')
        status_frame.pack(fill='x', side='bottom', padx=10, pady=5)
        
        self.status_label = ttk.Label(status_frame, 
                                     text="✅ 就绪 | ROS2 环境已加载",
                                     style='Status.TLabel')
        self.status_label.pack(side='left')
        
        # 时间显示
        self.time_label = ttk.Label(status_frame, text="", style='Info.TLabel')
        self.time_label.pack(side='right')
    
    # ========== 功能实现 ==========
    
    def log(self, message, level='INFO'):
        """添加日志"""
        timestamp = datetime.now().strftime("%H:%M:%S")
        level_icons = {'INFO': 'ℹ️', 'SUCCESS': '✅', 'WARNING': '⚠️', 'ERROR': '❌'}
        icon = level_icons.get(level, 'ℹ️')
        
        self.log_text.insert('end', f"[{timestamp}] {icon} {message}\n")
        self.log_text.see('end')
    
    def update_pdca_indicator(self, key, status):
        """更新PDCA指示灯"""
        colors = {'idle': 'gray', 'running': '#00ff00', 'error': '#ff0000', 'complete': '#00aaff'}
        color = colors.get(status, 'gray')
        
        indicator = self.pdca_indicators.get(key)
        if indicator:
            indicator.delete('light')
            indicator.create_oval(2, 2, 18, 18, fill=color, outline='white', tags='light')
        
        self.pdca_status[key]['status'] = status
    
    def start_module(self, key):
        """启动单个模块"""
        module_cmds = {
            'A': f"python3 {self.scripts_path}/spawn_targets.py --num {self.target_count.get()} --seed {int(time.time())}",
            'B': f"python3 {self.scripts_path}/gt_publisher.py",
            'C': f"python3 {self.scripts_path}/sensor_degradation.py",
            'D': f"python3 {self.scripts_path}/data_logger.py",
            'E': f"python3 {self.scripts_path}/risk_grid.py",
            'F': f"python3 {self.scripts_path}/target_tracker.py",
            'G': f"python3 {self.scripts_path}/analyze_episode.py",
        }
        
        cmd = module_cmds.get(key)
        if not cmd:
            return
        
        # 检查脚本是否存在
        script_name = cmd.split()[1]
        if not os.path.exists(script_name):
            self.log(f"脚本不存在: {script_name}", 'ERROR')
            return
        
        self.log(f"启动模块 {key}: {self.pdca_status[key]['name']}")
        self.update_pdca_indicator(key, 'running')
        
        def run():
            try:
                env = os.environ.copy()
                process = subprocess.Popen(
                    f"source ~/vrx_ws/install/setup.bash && {cmd}",
                    shell=True,
                    executable='/bin/bash',
                    env=env,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE
                )
                self.processes[key] = process
                
                # 读取输出
                stdout, stderr = process.communicate(timeout=60)
                
                if process.returncode == 0:
                    self.root.after(0, lambda: self.update_pdca_indicator(key, 'complete'))
                    self.root.after(0, lambda: self.log(f"模块 {key} 完成", 'SUCCESS'))
                else:
                    self.root.after(0, lambda: self.update_pdca_indicator(key, 'error'))
                    self.root.after(0, lambda: self.log(f"模块 {key} 出错: {stderr.decode()[:100]}", 'ERROR'))
                    
            except subprocess.TimeoutExpired:
                self.root.after(0, lambda: self.log(f"模块 {key} 运行中...", 'INFO'))
            except Exception as e:
                self.root.after(0, lambda: self.update_pdca_indicator(key, 'error'))
                self.root.after(0, lambda: self.log(f"模块 {key} 异常: {str(e)}", 'ERROR'))
        
        threading.Thread(target=run, daemon=True).start()
    
    def stop_module(self, key):
        """停止单个模块"""
        process = self.processes.get(key)
        if process:
            try:
                process.terminate()
                self.log(f"停止模块 {key}")
            except:
                pass
        self.update_pdca_indicator(key, 'idle')
    
    def start_full_pipeline(self):
        """启动完整流程"""
        self.log("🚀 启动完整验证流程...", 'INFO')
        
        # 依次启动各模块
        modules = ['A', 'B', 'F']  # 目标生成、真值发布、跟踪
        
        for i, key in enumerate(modules):
            self.root.after(i * 2000, lambda k=key: self.start_module(k))
        
        # 3秒后启动可视化
        self.root.after(6000, self.start_visualizer)
        
        self.log("流程启动完成，请查看可视化窗口", 'SUCCESS')
    
    def stop_all(self):
        """停止所有模块"""
        self.log("停止所有模块...")
        for key in self.pdca_status.keys():
            self.stop_module(key)
        
        # 终止所有相关进程
        subprocess.run("pkill -f 'spawn_targets\\|gt_publisher\\|target_tracker\\|tracking_visual'", 
                      shell=True, stderr=subprocess.DEVNULL)
        self.log("所有模块已停止", 'SUCCESS')
    
    def start_visualizer(self):
        """启动可视化"""
        script = self.scripts_path / "tracking_visualizer.py"
        if script.exists():
            subprocess.Popen(
                f"source ~/vrx_ws/install/setup.bash && python3 {script}",
                shell=True,
                executable='/bin/bash'
            )
            self.log("启动跟踪可视化器", 'SUCCESS')
        else:
            self.log("可视化脚本不存在", 'ERROR')
    
    def start_iterations(self):
        """开始迭代实验"""
        self.log(f"开始 {self.total_iterations.get()} 次迭代实验...")
        self.iteration_count.set(0)
        
        def run_iteration():
            for i in range(self.total_iterations.get()):
                if not self.running:
                    break
                
                self.iteration_count.set(i + 1)
                self.root.after(0, lambda i=i: self.update_progress(i + 1))
                self.root.after(0, lambda i=i: self.log(f"执行迭代 {i+1}/{self.total_iterations.get()}"))
                
                # 执行单次迭代
                self.run_single_iteration(i + 1)
                
                time.sleep(5)  # 迭代间隔
            
            self.root.after(0, lambda: self.log("所有迭代完成!", 'SUCCESS'))
        
        threading.Thread(target=run_iteration, daemon=True).start()
    
    def run_single_iteration(self, iteration_num):
        """执行单次迭代"""
        self.current_task_label.config(text=f"迭代 {iteration_num}: 生成目标...")
        
        # 这里可以调用完整的pipeline脚本
        try:
            result = subprocess.run(
                f"source ~/vrx_ws/install/setup.bash && "
                f"python3 {self.scripts_path}/spawn_targets.py --num {self.target_count.get()} --seed {iteration_num}",
                shell=True,
                executable='/bin/bash',
                capture_output=True,
                timeout=30
            )
        except:
            pass
    
    def update_progress(self, current):
        """更新进度"""
        total = self.total_iterations.get()
        progress = (current / total) * 100
        self.progress_var.set(progress)
        self.progress_label.config(text=f"{current}/{total}")
    
    def pause_iterations(self):
        """暂停迭代"""
        self.log("迭代已暂停")
    
    def stop_iterations(self):
        """停止迭代"""
        self.running = False
        self.log("迭代已停止")
    
    def analyze_results(self):
        """分析结果"""
        script = self.scripts_path / "analyze_episode.py"
        if script.exists():
            self.log("开始分析实验结果...")
            subprocess.Popen(
                f"source ~/vrx_ws/install/setup.bash && python3 {script}",
                shell=True,
                executable='/bin/bash'
            )
        else:
            self.log("分析脚本不存在", 'ERROR')
    
    def open_results_folder(self):
        """打开结果目录"""
        results_dir = self.results_path
        if results_dir.exists():
            subprocess.run(f"xdg-open {results_dir}", shell=True)
        else:
            results_dir.mkdir(parents=True, exist_ok=True)
            subprocess.run(f"xdg-open {results_dir}", shell=True)
    
    def reset_environment(self):
        """重置环境"""
        if messagebox.askyesno("确认", "确定要重置环境吗？这将停止所有进程并清除临时数据。"):
            self.stop_all()
            self.iteration_count.set(0)
            self.progress_var.set(0)
            self.progress_label.config(text="0/10")
            self.current_task_label.config(text="等待开始...")
            
            for key in self.pdca_status.keys():
                self.update_pdca_indicator(key, 'idle')
            
            self.log("环境已重置", 'SUCCESS')
    
    def clear_log(self):
        """清除日志"""
        self.log_text.delete('1.0', 'end')
    
    def save_log(self):
        """保存日志"""
        log_content = self.log_text.get('1.0', 'end')
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        log_file = self.outputs_path / f"log_{timestamp}.txt"
        
        log_file.parent.mkdir(parents=True, exist_ok=True)
        log_file.write_text(log_content)
        self.log(f"日志已保存: {log_file}", 'SUCCESS')
    
    def show_ros_topics(self):
        """显示ROS话题"""
        try:
            result = subprocess.run(
                "source ~/vrx_ws/install/setup.bash && ros2 topic list",
                shell=True,
                executable='/bin/bash',
                capture_output=True,
                text=True,
                timeout=5
            )
            self.log("当前ROS话题:\n" + result.stdout)
        except Exception as e:
            self.log(f"获取话题失败: {e}", 'ERROR')
    
    def start_status_update(self):
        """启动状态更新"""
        def update():
            if not self.running:
                return
            
            # 更新时间
            current_time = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            self.time_label.config(text=current_time)
            
            # 更新统计（通过ROS话题）
            self.update_stats()
            
            self.root.after(1000, update)
        
        update()
    
    def update_stats(self):
        """更新统计信息"""
        try:
            # 尝试获取跟踪目标数
            result = subprocess.run(
                "source ~/vrx_ws/install/setup.bash && ros2 topic echo /tracker/targets --once 2>/dev/null | grep 'num_tracks' | head -1",
                shell=True,
                executable='/bin/bash',
                capture_output=True,
                text=True,
                timeout=2
            )
            if result.stdout:
                import re
                match = re.search(r'num_tracks.*?(\d+)', result.stdout)
                if match:
                    tracks = int(match.group(1))
                    self.stats_labels['tracks'].config(text=f"📍 跟踪: {tracks}")
        except:
            pass
    
    def on_closing(self):
        """关闭窗口"""
        self.running = False
        self.stop_all()
        self.root.destroy()


def main():
    root = tk.Tk()
    app = VRXTaskPanel(root)
    root.mainloop()


if __name__ == "__main__":
    main()
