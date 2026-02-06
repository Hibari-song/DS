#!/usr/bin/env python3
"""
MASS Perception Control Panel
海上自主水面船舶多源协同感知系统控制面板

基于科研计划书：
复杂海况下海上自主水面船舶多源协同感知与动态认知方法研究

Author: Song Zihao
Date: 2025-01
"""

import tkinter as tk
from tkinter import ttk, messagebox
import subprocess
import threading
import os
import signal
import time
import re
from datetime import datetime
from concurrent.futures import ThreadPoolExecutor

# Strip emoji/symbols that may crash Tk on some systems
_EMOJI_RE = re.compile(
    "[" 
    "\U0001F1E6-\U0001F1FF"  # flags
    "\U0001F300-\U0001F5FF"
    "\U0001F600-\U0001F64F"
    "\U0001F680-\U0001F6FF"
    "\U0001F700-\U0001F77F"
    "\U0001F780-\U0001F7FF"
    "\U0001F800-\U0001F8FF"
    "\U0001F900-\U0001F9FF"
    "\U0001FA00-\U0001FA6F"
    "\U0001FA70-\U0001FAFF"
    "\u2600-\u27BF"          # misc symbols & dingbats
    "\u2300-\u23FF"          # misc technical (play/stop symbols)
    "\u200D\uFE0F"           # joiners/variation selectors
    "]+",
    flags=re.UNICODE,
)

def _strip_emoji(text):
    if not isinstance(text, str):
        return text
    return _EMOJI_RE.sub("", text)

# Patch common Tk widgets to avoid emoji crashes
_orig_label = tk.Label
_orig_label_frame = tk.LabelFrame
_orig_button = tk.Button
_orig_checkbutton = tk.Checkbutton

def _safe_label(*args, **kwargs):
    if "text" in kwargs:
        kwargs["text"] = _strip_emoji(kwargs["text"])
    return _orig_label(*args, **kwargs)

def _safe_label_frame(*args, **kwargs):
    if "text" in kwargs:
        kwargs["text"] = _strip_emoji(kwargs["text"])
    return _orig_label_frame(*args, **kwargs)

def _safe_button(*args, **kwargs):
    if "text" in kwargs:
        kwargs["text"] = _strip_emoji(kwargs["text"])
    return _orig_button(*args, **kwargs)

def _safe_checkbutton(*args, **kwargs):
    if "text" in kwargs:
        kwargs["text"] = _strip_emoji(kwargs["text"])
    return _orig_checkbutton(*args, **kwargs)

tk.Label = _safe_label
tk.LabelFrame = _safe_label_frame
tk.Button = _safe_button
tk.Checkbutton = _safe_checkbutton

# ROS2 (optional) for real-time stats
# Default: enabled; set MASS_UI_USE_RCLPY=0 to force CLI mode.
ROS_AVAILABLE = os.environ.get("MASS_UI_USE_RCLPY", "1") != "0"
if ROS_AVAILABLE:
    try:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import Float64, String
        from nav_msgs.msg import OccupancyGrid
    except Exception:
        ROS_AVAILABLE = False


if ROS_AVAILABLE:
    class _RosMonitor(Node):
        """ROS2 subscribers for MASS perception stats."""
        def __init__(self, state, state_lock):
            super().__init__("mass_perception_ui_monitor")
            self._state = state
            self._lock = state_lock
            self._last_grid_time = 0.0
            self._grid_interval = 0.3
            self._last_refined_time = 0.0

            self.create_subscription(Float64, "/mass/fusion_uncertainty",
                                     self._fusion_cb, 10)
            self.create_subscription(String, "/mass/target_stats",
                                     self._target_cb, 10)
            self.create_subscription(String, "/mass/compression_stats",
                                     self._compression_cb, 10)
            self.create_subscription(OccupancyGrid, "/mass/risk_grid_map_local_refined",
                                     self._grid_refined_cb, 10)
            self.create_subscription(OccupancyGrid, "/mass/risk_grid_map_local",
                                     self._grid_local_cb, 10)

        def _fusion_cb(self, msg: Float64):
            with self._lock:
                self._state["fusion_uncertainty"] = msg.data
                self._state["last_fusion_time"] = time.time()

        def _target_cb(self, msg: String):
            with self._lock:
                self._state["target_stats_raw"] = msg.data
                self._state["last_target_time"] = time.time()

        def _compression_cb(self, msg: String):
            with self._lock:
                self._state["compression_stats_raw"] = msg.data
                self._state["last_compression_time"] = time.time()

        def _grid_refined_cb(self, msg: OccupancyGrid):
            self._last_refined_time = time.time()
            self._handle_grid(msg, source="refined")

        def _grid_local_cb(self, msg: OccupancyGrid):
            now = time.time()
            if (now - self._last_refined_time) < 1.0:
                return
            self._handle_grid(msg, source="local")

        def _handle_grid(self, msg: OccupancyGrid, source: str):
            now = time.time()
            if now - self._last_grid_time < self._grid_interval:
                return
            dt = now - self._last_grid_time if self._last_grid_time > 0 else None
            self._last_grid_time = now

            data = list(msg.data)
            if not data:
                return

            unknown = 0
            high = 0
            medium = 0
            low = 0
            safe = 0

            for v in data:
                if v < 0:
                    unknown += 1
                elif v >= 70:
                    high += 1
                elif v >= 40:
                    medium += 1
                elif v >= 20:
                    low += 1
                else:
                    safe += 1

            with self._lock:
                self._state["grid_stats"] = {
                    "high": high,
                    "medium": medium,
                    "low": low,
                    "safe": safe,
                    "unknown": unknown,
                    "total": len(data),
                }
                self._state["grid_local"] = {
                    "data": data,
                    "width": msg.info.width,
                    "height": msg.info.height,
                    "resolution": msg.info.resolution,
                    "frame_id": msg.header.frame_id,
                }
                self._state["grid_source"] = source
                self._state["last_grid_time"] = now
                self._state["grid_fps"] = (1.0 / dt) if dt and dt > 0 else None

class MASSPerceptionPanel:
    def __init__(self, root):
        self.root = root
        self.root.title("MASS多源协同感知系统 - 控制面板")
        self.root.geometry("1200x900")
        self.root.configure(bg='#1a1a2e')
        
        # 进程管理
        self.processes = {}
        self.executor = ThreadPoolExecutor(max_workers=8)
        
        # 状态变量
        self.running = True
        self.simulation_running = False

        # ROS2 监控状态
        self.ros_available = ROS_AVAILABLE
        self.ros_state = {
            "fusion_uncertainty": None,
            "target_stats_raw": None,
            "compression_stats_raw": None,
            "grid_stats": None,
            "grid_local": None,
            "grid_source": None,
            "last_fusion_time": None,
            "last_target_time": None,
            "last_compression_time": None,
            "last_grid_time": None,
        }
        self.ros_lock = threading.Lock()
        self.ros_node = None
        self.ros_thread = None
        
        # 环境条件
        self.weather_var = tk.StringVar(value="CLEAR")
        self.sea_state_var = tk.StringVar(value="2")

        # 启动与仿真
        self.world_var = tk.StringVar(value="sydney_regatta")

        # 栅格与算法参数
        self.grid_width_var = tk.StringVar(value="4000.0")
        self.grid_height_var = tk.StringVar(value="4000.0")
        self.grid_resolution_var = tk.StringVar(value="5.0")
        self.local_map_forward_var = tk.StringVar(value="2000.0")
        self.local_map_backward_var = tk.StringVar(value="2000.0")
        self.local_map_half_width_var = tk.StringVar(value="2000.0")
        self.local_map_resolution_var = tk.StringVar(value="5.0")
        self.local_map_radius_var = tk.StringVar(value="2000.0")
        self.max_lidar_rate_var = tk.StringVar(value="5.0")
        self.max_scan_rate_var = tk.StringVar(value="5.0")
        self.fusion_rate_var = tk.StringVar(value="10.0")
        self.algorithm_level_var = tk.StringVar(value="3")
        self.confirm_var = tk.StringVar(value="5")
        self.loss_var = tk.StringVar(value="10")
        self.max_cells_var = tk.StringVar(value="100")
        self.max_targets_var = tk.StringVar(value="20")
        self.value_threshold_var = tk.StringVar(value="0.3")
        self.bandwidth_var = tk.StringVar(value="10000")
        self.compression_rate_var = tk.StringVar(value="2.0")
        self.use_incremental_var = tk.BooleanVar(value=True)
        self.compression_level_var = tk.StringVar(value="3")

        # 深度学习与视频测试
        self.dl_config_var = tk.StringVar(
            value="~/vrx_ws/zihao_env/configs/mass_dl_config.yaml"
        )
        self.video_path_var = tk.StringVar(value="/path/to/real_video.mp4")
        self.video_topic_var = tk.StringVar(value="/mass/real_video/image_raw")
        self.video_fps_var = tk.StringVar(value="15")
        self.video_loop_var = tk.BooleanVar(value=True)
        self.video_frame_id_var = tk.StringVar(value="camera")
        self.dnn_model_var = tk.StringVar(
            value="~/vrx_ws/zihao_env/models/fusion_refiner.pt"
        )
        self.dnn_data_var = tk.StringVar(
            value="~/vrx_ws/zihao_env/datasets/fusion_local.npz"
        )
        self.dnn_refiner_var = tk.BooleanVar(value=True)
        
        # 创建界面
        self.setup_ui()

        # 启动ROS监控
        if self.ros_available:
            self.start_ros_monitor()
        
        # 启动状态更新
        self.update_status()
        self.update_stats()
    
    def setup_ui(self):
        """设置用户界面"""
        # 标题
        title_frame = tk.Frame(self.root, bg='#16213e')
        title_frame.pack(fill='x', padx=10, pady=5)
        
        title = tk.Label(title_frame, 
                        text="🚢 MASS 多源协同感知与动态认知系统",
                        font=('SimHei', 20, 'bold'),
                        fg='#00d9ff', bg='#16213e')
        title.pack(pady=10)
        
        subtitle = tk.Label(title_frame,
                           text="Maritime Autonomous Surface Ships Multi-Source Collaborative Perception",
                           font=('Arial', 10),
                           fg='#888888', bg='#16213e')
        subtitle.pack()
        
        # 主框架
        main_frame = tk.Frame(self.root, bg='#1a1a2e')
        main_frame.pack(fill='both', expand=True, padx=10, pady=5)
        
        # 左侧面板 - 系统控制
        left_frame = tk.Frame(main_frame, bg='#1a1a2e', width=400)
        left_frame.pack(side='left', fill='y', padx=5)
        
        self.create_simulation_control(left_frame)
        self.create_system_control(left_frame)
        self.create_environment_settings(left_frame)
        self.create_algorithm_settings(left_frame)
        self.create_dl_control(left_frame)
        
        # 中间面板 - 状态显示
        middle_frame = tk.Frame(main_frame, bg='#1a1a2e', width=400)
        middle_frame.pack(side='left', fill='both', expand=True, padx=5)
        
        self.create_status_panel(middle_frame)
        self.create_perception_stats(middle_frame)
        
        # 右侧面板 - 日志和信息
        right_frame = tk.Frame(main_frame, bg='#1a1a2e', width=400)
        right_frame.pack(side='right', fill='both', expand=True, padx=5)
        
        self.create_info_panel(right_frame)
        self.create_log_panel(right_frame)

    def create_simulation_control(self, parent):
        """创建仿真控制区域"""
        frame = tk.LabelFrame(parent, text="🛰️ 仿真控制",
                             font=('SimHei', 12, 'bold'),
                             fg='#66ffcc', bg='#16213e',
                             labelanchor='n')
        frame.pack(fill='x', pady=5)

        # 世界选择
        world_frame = tk.Frame(frame, bg='#16213e')
        world_frame.pack(fill='x', padx=10, pady=5)
        tk.Label(world_frame, text="场景世界:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')

        world_options = [
            "sydney_regatta",
            "simple_demo",
            "stationkeeping_task",
            "wayfinding_task",
            "perception_task",
            "sydney_regatta_wavy_foggy",
        ]
        world_combo = ttk.Combobox(world_frame, textvariable=self.world_var,
                                  values=world_options, width=20, state='readonly')
        world_combo.pack(side='right')

        # 启动/停止按钮
        btn_start = tk.Button(frame, text="🌊 启动VRX仿真",
                             font=('SimHei', 10, 'bold'),
                             bg='#0088ff', fg='white',
                             activebackground='#3399ff',
                             command=self.start_vrx_sim)
        btn_start.pack(fill='x', padx=10, pady=4)

        btn_stop = tk.Button(frame, text="🛑 停止VRX仿真",
                            font=('SimHei', 10),
                            bg='#444444', fg='white',
                            activebackground='#666666',
                            command=self.stop_vrx_sim)
        btn_stop.pack(fill='x', padx=10, pady=4)

    def create_dl_control(self, parent):
        """创建深度学习与视频测试控制"""
        frame = tk.LabelFrame(parent, text="🧠 深度学习 / 视频测试",
                             font=('SimHei', 12, 'bold'),
                             fg='#ff88aa', bg='#16213e',
                             labelanchor='n')
        frame.pack(fill='x', pady=5)

        # DL配置
        cfg_frame = tk.Frame(frame, bg='#16213e')
        cfg_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(cfg_frame, text="DL配置:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(cfg_frame, textvariable=self.dl_config_var, width=28).pack(side='right')

        btn_dl_start = tk.Button(frame, text="▶ 启动DL感知",
                                font=('SimHei', 10),
                                bg='#aa5577', fg='white',
                                command=self.start_dl)
        btn_dl_start.pack(fill='x', padx=10, pady=3)

        btn_dl_stop = tk.Button(frame, text="■ 停止DL感知",
                               font=('SimHei', 10),
                               bg='#553344', fg='white',
                               command=self.stop_dl)
        btn_dl_stop.pack(fill='x', padx=10, pady=3)

        ttk.Separator(frame, orient='horizontal').pack(fill='x', padx=5, pady=6)

        # 视频输入
        path_frame = tk.Frame(frame, bg='#16213e')
        path_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(path_frame, text="视频路径:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(path_frame, textvariable=self.video_path_var, width=28).pack(side='right')

        topic_frame = tk.Frame(frame, bg='#16213e')
        topic_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(topic_frame, text="话题:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(topic_frame, textvariable=self.video_topic_var, width=28).pack(side='right')

        fps_frame = tk.Frame(frame, bg='#16213e')
        fps_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(fps_frame, text="FPS:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(fps_frame, textvariable=self.video_fps_var, width=8).pack(side='right')

        loop_frame = tk.Frame(frame, bg='#16213e')
        loop_frame.pack(fill='x', padx=10, pady=3)
        tk.Checkbutton(loop_frame, text="循环播放",
                       variable=self.video_loop_var,
                       bg='#16213e', fg='white',
                       selectcolor='#16213e',
                       activebackground='#16213e',
                       activeforeground='white').pack(side='left')

        btn_vid_start = tk.Button(frame, text="▶ 启动视频输入",
                                 font=('SimHei', 10),
                                 bg='#aa8833', fg='white',
                                 command=self.start_video_input)
        btn_vid_start.pack(fill='x', padx=10, pady=3)

        btn_vid_stop = tk.Button(frame, text="■ 停止视频输入",
                                font=('SimHei', 10),
                                bg='#554411', fg='white',
                                command=self.stop_video_input)
        btn_vid_stop.pack(fill='x', padx=10, pady=3)

        ttk.Separator(frame, orient='horizontal').pack(fill='x', padx=5, pady=6)

        # DNN 融合优化
        dnn_title = tk.Label(frame, text="DNN融合优化:",
                            font=('SimHei', 10), fg='#cccccc', bg='#16213e')
        dnn_title.pack(anchor='w', padx=10, pady=(2, 2))

        model_frame = tk.Frame(frame, bg='#16213e')
        model_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(model_frame, text="模型:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(model_frame, textvariable=self.dnn_model_var, width=28).pack(side='right')

        data_frame = tk.Frame(frame, bg='#16213e')
        data_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(data_frame, text="数据集:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(data_frame, textvariable=self.dnn_data_var, width=28).pack(side='right')

        auto_frame = tk.Frame(frame, bg='#16213e')
        auto_frame.pack(fill='x', padx=10, pady=2)
        tk.Checkbutton(auto_frame, text="启动时自动启用",
                       variable=self.dnn_refiner_var,
                       bg='#16213e', fg='white',
                       selectcolor='#16213e',
                       activebackground='#16213e',
                       activeforeground='white').pack(side='left')

        btn_dnn_collect = tk.Button(frame, text="📥 采集训练数据",
                                   font=('SimHei', 10),
                                   bg='#5555aa', fg='white',
                                   command=self.start_dnn_dataset_collection)
        btn_dnn_collect.pack(fill='x', padx=10, pady=3)

        btn_dnn_collect_stop = tk.Button(frame, text="■ 停止数据采集",
                                        font=('SimHei', 10),
                                        bg='#444466', fg='white',
                                        command=self.stop_dnn_dataset_collection)
        btn_dnn_collect_stop.pack(fill='x', padx=10, pady=3)

        btn_dnn_train = tk.Button(frame, text="⚙ 训练DNN模型",
                                 font=('SimHei', 10),
                                 bg='#4466aa', fg='white',
                                 command=self.train_dnn_refiner)
        btn_dnn_train.pack(fill='x', padx=10, pady=3)

        btn_dnn_start = tk.Button(frame, text="▶ 启动DNN融合优化",
                                 font=('SimHei', 10),
                                 bg='#338866', fg='white',
                                 command=self.start_dnn_refiner)
        btn_dnn_start.pack(fill='x', padx=10, pady=3)

        btn_dnn_stop = tk.Button(frame, text="■ 停止DNN融合优化",
                                font=('SimHei', 10),
                                bg='#335544', fg='white',
                                command=self.stop_dnn_refiner)
        btn_dnn_stop.pack(fill='x', padx=10, pady=3)
    
    def create_system_control(self, parent):
        """创建系统控制区域"""
        frame = tk.LabelFrame(parent, text="📡 系统控制",
                             font=('SimHei', 12, 'bold'),
                             fg='#00d9ff', bg='#16213e',
                             labelanchor='n')
        frame.pack(fill='x', pady=5)
        
        # 一键启动
        btn_start_all = tk.Button(frame, text="🚀 一键启动感知系统",
                                 font=('SimHei', 11, 'bold'),
                                 bg='#00aa55', fg='white',
                                 activebackground='#00cc66',
                                 command=self.start_perception_system)
        btn_start_all.pack(fill='x', padx=10, pady=5)
        
        # 停止按钮
        btn_stop_all = tk.Button(frame, text="⏹ 停止所有节点",
                                font=('SimHei', 11),
                                bg='#cc3333', fg='white',
                                activebackground='#ff4444',
                                command=self.stop_all_nodes)
        btn_stop_all.pack(fill='x', padx=10, pady=5)
        
        # 分隔线
        ttk.Separator(frame, orient='horizontal').pack(fill='x', padx=5, pady=10)
        
        # 单独启动按钮
        buttons = [
            ("🎯 传感器融合节点", self.start_sensor_fusion),
            ("🗺️ 栅格地图节点", self.start_grid_map),
            ("🔍 目标辨识节点", self.start_target_identification),
            ("📦 数据压缩节点", self.start_data_compression),
        ]
        
        for text, cmd in buttons:
            btn = tk.Button(frame, text=text,
                          font=('SimHei', 10),
                          bg='#2d4059', fg='white',
                          activebackground='#3d5069',
                          command=cmd)
            btn.pack(fill='x', padx=10, pady=2)
    
    def create_environment_settings(self, parent):
        """创建环境条件设置"""
        frame = tk.LabelFrame(parent, text="🌊 环境条件设置",
                             font=('SimHei', 12, 'bold'),
                             fg='#ffaa00', bg='#16213e',
                             labelanchor='n')
        frame.pack(fill='x', pady=5)
        
        # 天气条件
        weather_frame = tk.Frame(frame, bg='#16213e')
        weather_frame.pack(fill='x', padx=10, pady=5)
        
        tk.Label(weather_frame, text="天气条件:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        
        weather_options = ["CLEAR", "LIGHT_FOG", "DENSE_FOG", "RAIN", "HEAVY_RAIN", "SNOW"]
        weather_combo = ttk.Combobox(weather_frame, textvariable=self.weather_var,
                                    values=weather_options, width=15, state='readonly')
        weather_combo.pack(side='right')
        
        # 海况等级
        sea_frame = tk.Frame(frame, bg='#16213e')
        sea_frame.pack(fill='x', padx=10, pady=5)
        
        tk.Label(sea_frame, text="海况等级(Douglas):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        
        sea_options = ["0-平静", "1-微浪", "2-轻浪", "3-中浪", "4-大浪", "5-巨浪", "6-狂浪"]
        sea_combo = ttk.Combobox(sea_frame, textvariable=self.sea_state_var,
                                values=[str(i) for i in range(7)], width=15, state='readonly')
        sea_combo.pack(side='right')
        
        # 应用按钮
        btn_apply = tk.Button(frame, text="应用环境设置",
                             font=('SimHei', 10),
                             bg='#ff6600', fg='white',
                             command=self.apply_environment)
        btn_apply.pack(fill='x', padx=10, pady=5)
    
    def create_algorithm_settings(self, parent):
        """创建算法参数设置"""
        frame = tk.LabelFrame(parent, text="⚙️ 算法参数",
                             font=('SimHei', 12, 'bold'),
                             fg='#00ff88', bg='#16213e',
                             labelanchor='n')
        frame.pack(fill='x', pady=5)

        # 栅格地图参数
        grid_frame = tk.Frame(frame, bg='#16213e')
        grid_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(grid_frame, text="栅格宽度(m):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(grid_frame, textvariable=self.grid_width_var, width=10).pack(side='right')

        grid_frame2 = tk.Frame(frame, bg='#16213e')
        grid_frame2.pack(fill='x', padx=10, pady=3)
        tk.Label(grid_frame2, text="栅格高度(m):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(grid_frame2, textvariable=self.grid_height_var, width=10).pack(side='right')

        grid_frame3 = tk.Frame(frame, bg='#16213e')
        grid_frame3.pack(fill='x', padx=10, pady=3)
        tk.Label(grid_frame3, text="分辨率(m):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(grid_frame3, textvariable=self.grid_resolution_var, width=10).pack(side='right')

        ttk.Separator(frame, orient='horizontal').pack(fill='x', padx=5, pady=6)

        # 局部可视区域参数
        local_title = tk.Label(frame, text="可视区域(前方栅格):",
                              font=('SimHei', 10), fg='#cccccc', bg='#16213e')
        local_title.pack(anchor='w', padx=10, pady=(2, 2))

        local_frame1 = tk.Frame(frame, bg='#16213e')
        local_frame1.pack(fill='x', padx=10, pady=2)
        tk.Label(local_frame1, text="前向距离(m):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(local_frame1, textvariable=self.local_map_forward_var, width=10).pack(side='right')

        local_frame1b = tk.Frame(frame, bg='#16213e')
        local_frame1b.pack(fill='x', padx=10, pady=2)
        tk.Label(local_frame1b, text="后向距离(m):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(local_frame1b, textvariable=self.local_map_backward_var, width=10).pack(side='right')

        local_frame2 = tk.Frame(frame, bg='#16213e')
        local_frame2.pack(fill='x', padx=10, pady=2)
        tk.Label(local_frame2, text="半宽(m):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(local_frame2, textvariable=self.local_map_half_width_var, width=10).pack(side='right')

        local_frame3 = tk.Frame(frame, bg='#16213e')
        local_frame3.pack(fill='x', padx=10, pady=2)
        tk.Label(local_frame3, text="可视半径(m):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(local_frame3, textvariable=self.local_map_radius_var, width=10).pack(side='right')

        local_frame4 = tk.Frame(frame, bg='#16213e')
        local_frame4.pack(fill='x', padx=10, pady=2)
        tk.Label(local_frame4, text="局部分辨率(m):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(local_frame4, textvariable=self.local_map_resolution_var, width=10).pack(side='right')

        rate_frame1 = tk.Frame(frame, bg='#16213e')
        rate_frame1.pack(fill='x', padx=10, pady=2)
        tk.Label(rate_frame1, text="LiDAR处理率(Hz):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(rate_frame1, textvariable=self.max_lidar_rate_var, width=10).pack(side='right')

        rate_frame2 = tk.Frame(frame, bg='#16213e')
        rate_frame2.pack(fill='x', padx=10, pady=2)
        tk.Label(rate_frame2, text="Scan处理率(Hz):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(rate_frame2, textvariable=self.max_scan_rate_var, width=10).pack(side='right')

        ttk.Separator(frame, orient='horizontal').pack(fill='x', padx=5, pady=6)

        # 传感器融合参数
        fusion_frame = tk.Frame(frame, bg='#16213e')
        fusion_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(fusion_frame, text="融合更新率(Hz):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(fusion_frame, textvariable=self.fusion_rate_var, width=10).pack(side='right')

        algo_frame = tk.Frame(frame, bg='#16213e')
        algo_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(algo_frame, text="算法迭代(1-3):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(algo_frame, textvariable=self.algorithm_level_var, width=10).pack(side='right')

        # 目标辨识参数
        confirm_frame = tk.Frame(frame, bg='#16213e')
        confirm_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(confirm_frame, text="确认帧数:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(confirm_frame, textvariable=self.confirm_var, width=10).pack(side='right')

        loss_frame = tk.Frame(frame, bg='#16213e')
        loss_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(loss_frame, text="丢失阈值:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(loss_frame, textvariable=self.loss_var, width=10).pack(side='right')

        ttk.Separator(frame, orient='horizontal').pack(fill='x', padx=5, pady=6)

        # 数据压缩参数
        cell_frame = tk.Frame(frame, bg='#16213e')
        cell_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(cell_frame, text="最大栅格数:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(cell_frame, textvariable=self.max_cells_var, width=10).pack(side='right')

        target_frame = tk.Frame(frame, bg='#16213e')
        target_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(target_frame, text="最大目标数:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(target_frame, textvariable=self.max_targets_var, width=10).pack(side='right')

        value_frame = tk.Frame(frame, bg='#16213e')
        value_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(value_frame, text="压缩阈值:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(value_frame, textvariable=self.value_threshold_var, width=10).pack(side='right')

        bandwidth_frame = tk.Frame(frame, bg='#16213e')
        bandwidth_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(bandwidth_frame, text="带宽限制(B/s):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(bandwidth_frame, textvariable=self.bandwidth_var, width=10).pack(side='right')

        rate_frame = tk.Frame(frame, bg='#16213e')
        rate_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(rate_frame, text="压缩更新率(Hz):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(rate_frame, textvariable=self.compression_rate_var, width=10).pack(side='right')

        inc_frame = tk.Frame(frame, bg='#16213e')
        inc_frame.pack(fill='x', padx=10, pady=3)
        tk.Checkbutton(inc_frame, text="增量压缩",
                       variable=self.use_incremental_var,
                       bg='#16213e', fg='white',
                       selectcolor='#16213e',
                       activebackground='#16213e',
                       activeforeground='white').pack(side='left')

        comm_frame = tk.Frame(frame, bg='#16213e')
        comm_frame.pack(fill='x', padx=10, pady=3)
        tk.Label(comm_frame, text="通信迭代(1-3):",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        tk.Entry(comm_frame, textvariable=self.compression_level_var, width=10).pack(side='right')

        # 应用按钮
        btn_apply = tk.Button(frame, text="应用算法参数",
                             font=('SimHei', 10),
                             bg='#00aa88', fg='white',
                             command=self.apply_algorithm_settings)
        btn_apply.pack(fill='x', padx=10, pady=6)
    
    def create_status_panel(self, parent):
        """创建状态显示面板"""
        frame = tk.LabelFrame(parent, text="📊 系统状态",
                             font=('SimHei', 12, 'bold'),
                             fg='#00d9ff', bg='#16213e',
                             labelanchor='n')
        frame.pack(fill='x', pady=5)
        
        # 节点状态
        self.status_labels = {}
        nodes = [
            ("sensor_fusion", "传感器融合"),
            ("target_identification", "目标辨识"),
            ("data_compression", "数据压缩"),
            ("grid_map", "栅格地图"),
            ("dnn_refiner", "DNN融合"),
        ]
        
        for node_id, node_name in nodes:
            node_frame = tk.Frame(frame, bg='#16213e')
            node_frame.pack(fill='x', padx=10, pady=3)
            
            tk.Label(node_frame, text=f"{node_name}:",
                    font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
            
            status = tk.Label(node_frame, text="⚫ 未启动",
                            font=('SimHei', 10), fg='#666666', bg='#16213e')
            status.pack(side='right')
            self.status_labels[node_id] = status

        ttk.Separator(frame, orient='horizontal').pack(fill='x', padx=5, pady=6)

        # 传感器状态
        sensor_title = tk.Label(frame, text="传感器连接:",
                               font=('SimHei', 10), fg='#cccccc', bg='#16213e')
        sensor_title.pack(anchor='w', padx=10, pady=2)

        self.sensor_labels = {}
        sensors = [
            ("gps", "GPS"),
            ("imu", "IMU"),
            ("lidar", "LiDAR"),
            ("camera", "Camera"),
        ]
        for key, name in sensors:
            s_frame = tk.Frame(frame, bg='#16213e')
            s_frame.pack(fill='x', padx=10, pady=2)
            tk.Label(s_frame, text=f"{name}:",
                    font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
            lbl = tk.Label(s_frame, text="--",
                          font=('SimHei', 10), fg='#666666', bg='#16213e')
            lbl.pack(side='right')
            self.sensor_labels[key] = lbl

        # ROS监控状态
        ros_frame = tk.Frame(frame, bg='#16213e')
        ros_frame.pack(fill='x', padx=10, pady=2)
        tk.Label(ros_frame, text="ROS监控:",
                font=('SimHei', 10), fg='white', bg='#16213e').pack(side='left')
        self.ros_status_label = tk.Label(ros_frame, text="--",
                                        font=('SimHei', 10), fg='#666666', bg='#16213e')
        self.ros_status_label.pack(side='right')
    
    def create_perception_stats(self, parent):
        """创建感知统计面板"""
        frame = tk.LabelFrame(parent, text="📈 感知统计",
                             font=('SimHei', 12, 'bold'),
                             fg='#ff6600', bg='#16213e',
                             labelanchor='n')
        frame.pack(fill='both', expand=True, pady=5)
        
        # 统计信息
        self.stats_text = tk.Text(frame, height=12,
                                 font=('Consolas', 10),
                                 bg='#0f0f1a', fg='#00ff88',
                                 insertbackground='white')
        self.stats_text.pack(fill='x', expand=False, padx=5, pady=5)
        
        # 初始内容
        self.stats_text.insert('1.0', """
╔══════════════════════════════════════════╗
║     MASS 多源协同感知系统 - 统计面板      ║
╠══════════════════════════════════════════╣
║ 栅格地图:                                 ║
║   - 高风险区域: --                        ║
║   - 中风险区域: --                        ║
║   - 未知区域: --                          ║
║   - 平均不确定性: --.--                   ║
╠══════════════════════════════════════════╣
║ 目标检测:                                 ║
║   - 确认目标: --                          ║
║   - 候选目标: --                          ║
║   - 海浪干扰: --                          ║
╠══════════════════════════════════════════╣
║ 数据压缩:                                 ║
║   - 压缩率: --.-- %                       ║
║   - 传输速率: ---- B/s                    ║
╚══════════════════════════════════════════╝
""")
        self.stats_text.config(state='disabled')

        # 实时平面栅格图
        grid_title = tk.Label(frame, text="实时平面栅格风险图 (前方)",
                             font=('SimHei', 10),
                             fg='#cccccc', bg='#16213e')
        grid_title.pack(anchor='w', padx=10, pady=(4, 2))

        self.grid_canvas = tk.Canvas(frame, width=260, height=260,
                                    bg='#0f0f1a', highlightthickness=0)
        self.grid_canvas.pack(padx=10, pady=(0, 4))

        self.grid_canvas_info = tk.Label(frame, text="来源: --",
                                        font=('SimHei', 9),
                                        fg='#888888', bg='#16213e')
        self.grid_canvas_info.pack(anchor='w', padx=10, pady=(0, 6))
    
    def create_info_panel(self, parent):
        """创建信息面板"""
        frame = tk.LabelFrame(parent, text="ℹ️ 研究背景",
                             font=('SimHei', 12, 'bold'),
                             fg='#aa88ff', bg='#16213e',
                             labelanchor='n')
        frame.pack(fill='x', pady=5)
        
        info_text = """
【论文题目】
复杂海况下海上自主水面船舶
多源协同感知与动态认知方法研究

【研究内容】
1. 多源传感器融合方法
   • LiDAR/雷达/视觉数据融合
   • Dempster-Shafer证据理论
   • 自适应权重冲突消解

2. 动态目标辨识
   • 海浪干扰识别与滤除
   • 时序特征分析
   • 运动学约束验证

3. 通信受限数据压缩
   • 基于证据熵的信息价值评估
   • 关键信息提取与压缩
   • 增量更新传输
        """
        
        info_label = tk.Label(frame, text=info_text,
                             font=('SimHei', 9),
                             fg='#cccccc', bg='#16213e',
                             justify='left')
        info_label.pack(padx=10, pady=5)
    
    def create_log_panel(self, parent):
        """创建日志面板"""
        frame = tk.LabelFrame(parent, text="📝 系统日志",
                             font=('SimHei', 12, 'bold'),
                             fg='#ffffff', bg='#16213e',
                             labelanchor='n')
        frame.pack(fill='both', expand=True, pady=5)
        
        # 日志文本
        self.log_text = tk.Text(frame, height=15,
                               font=('Consolas', 9),
                               bg='#0a0a14', fg='#aaaaaa',
                               insertbackground='white')
        self.log_text.pack(fill='both', expand=True, padx=5, pady=5)
        
        # 滚动条
        scrollbar = tk.Scrollbar(self.log_text)
        scrollbar.pack(side='right', fill='y')
        self.log_text.config(yscrollcommand=scrollbar.set)
        scrollbar.config(command=self.log_text.yview)
        
        self.log("[系统] MASS感知系统控制面板已启动")

    def _run_cmd(self, cmd, timeout=3):
        """运行命令并返回输出"""
        try:
            result = subprocess.run(
                cmd, shell=True, executable='/bin/bash',
                capture_output=True, text=True, timeout=timeout
            )
            return result.stdout.strip()
        except Exception:
            return ""

    def _ros_cmd(self, cmd):
        return f"source /opt/ros/humble/setup.bash && source ~/vrx_ws/install/setup.bash && {cmd}"

    def start_ros_monitor(self):
        """启动ROS2订阅监控"""
        if not self.ros_available or self.ros_thread:
            return

        def spin():
            try:
                rclpy.init()
                self.ros_node = _RosMonitor(self.ros_state, self.ros_lock)
                rclpy.spin(self.ros_node)
            except Exception as e:
                self.ros_available = False
                self.root.after(0, lambda: self.log(f"[ROS] 监控启动失败，已切换CLI: {e}"))
            finally:
                try:
                    if self.ros_node:
                        self.ros_node.destroy_node()
                except Exception:
                    pass
                try:
                    rclpy.shutdown()
                except Exception:
                    pass

        self.ros_thread = threading.Thread(target=spin, daemon=True)
        self.ros_thread.start()
    
    def log(self, message):
        """添加日志"""
        def _append():
            timestamp = datetime.now().strftime("%H:%M:%S")
            self.log_text.insert('end', f"[{timestamp}] {message}\n")
            self.log_text.see('end')

        if threading.current_thread() is threading.main_thread():
            _append()
        else:
            self.root.after(0, _append)

    def start_vrx_sim(self):
        """启动VRX仿真"""
        if 'vrx_sim' in self.processes and self.processes['vrx_sim'].poll() is None:
            self.log("[系统] VRX仿真已在运行")
            return

        world = self.world_var.get().strip()
        if not world:
            world = "sydney_regatta"

        self.log(f"[系统] 启动VRX仿真 (world={world})")
        cmd = (
            "cd ~/vrx_ws && source install/setup.bash && "
            f"ros2 launch vrx_gz competition.launch.py world:={world}"
        )
        try:
            process = subprocess.Popen(
                cmd,
                shell=True,
                executable='/bin/bash',
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                preexec_fn=os.setsid
            )
            self.processes['vrx_sim'] = process
        except Exception as e:
            self.log(f"[错误] 启动VRX失败: {e}")

    def stop_vrx_sim(self):
        """停止VRX仿真"""
        self.log("[系统] 正在停止VRX仿真...")
        proc = self.processes.get('vrx_sim')
        if proc:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except Exception:
                pass
            self.processes.pop('vrx_sim', None)

        # 额外清理
        subprocess.run("pkill -f 'gz sim' 2>/dev/null", shell=True)
        subprocess.run("pkill -f 'vrx_gz' 2>/dev/null", shell=True)
        self.log("[系统] VRX仿真已停止")

    def start_dl(self):
        """启动深度学习感知"""
        if self.processes.get('dl_node') and self.processes['dl_node'].poll() is None:
            self.log("[DL] 感知已在运行")
            return

        cfg = os.path.expanduser(self.dl_config_var.get().strip())
        if not cfg:
            self.log("[DL] 配置路径为空")
            return

        cmd = (
            "cd ~/vrx_ws && source install/setup.bash && "
            f"python3 ~/vrx_ws/zihao_env/scripts/mass_dl_perception_node.py --config {cfg}"
        )
        try:
            proc = subprocess.Popen(
                cmd, shell=True, executable='/bin/bash',
                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                preexec_fn=os.setsid
            )
            self.processes['dl_node'] = proc
            self.log("[DL] 深度学习感知已启动")
        except Exception as e:
            self.log(f"[DL] 启动失败: {e}")

    def stop_dl(self):
        """停止深度学习感知"""
        proc = self.processes.get('dl_node')
        if proc:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except Exception:
                pass
            self.processes.pop('dl_node', None)
        subprocess.run("pkill -f mass_dl_perception_node.py 2>/dev/null", shell=True)
        self.log("[DL] 深度学习感知已停止")

    def train_dnn_refiner(self):
        """训练DNN融合优化模型"""
        model_path = os.path.expanduser(self.dnn_model_var.get().strip())
        data_path = os.path.expanduser(self.dnn_data_var.get().strip())
        if not model_path:
            self.log("[DNN] 模型路径为空")
            return
        if not data_path:
            self.log("[DNN] 数据集路径为空")
            return

        def _train():
            cmd = (
                "cd ~/vrx_ws && "
                f"python3 ~/vrx_ws/zihao_env/scripts/train_fusion_refiner.py "
                f"--data {data_path} --out {model_path}"
            )
            self.log("[DNN] 开始训练融合优化模型...")
            try:
                subprocess.run(cmd, shell=True, executable='/bin/bash', check=True)
                self.log("[DNN] 训练完成")
            except Exception as e:
                self.log(f"[DNN] 训练失败: {e}")

        threading.Thread(target=_train, daemon=True).start()

    def start_dnn_dataset_collection(self):
        """采集DNN训练数据"""
        if self.processes.get('dnn_dataset') and self.processes['dnn_dataset'].poll() is None:
            self.log("[DNN] 数据采集已在运行")
            return

        data_path = os.path.expanduser(self.dnn_data_var.get().strip())
        if not data_path:
            self.log("[DNN] 数据集路径为空")
            return

        cmd = (
            "cd ~/vrx_ws && source install/setup.bash && "
            f"python3 ~/vrx_ws/zihao_env/scripts/collect_fusion_dataset.py "
            f"--topic /mass/risk_grid_map_local --out {data_path} --max-frames 2000"
        )
        try:
            proc = subprocess.Popen(
                cmd, shell=True, executable='/bin/bash',
                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                preexec_fn=os.setsid
            )
            self.processes['dnn_dataset'] = proc
            self.log("[DNN] 数据采集已启动")
        except Exception as e:
            self.log(f"[DNN] 数据采集失败: {e}")

    def stop_dnn_dataset_collection(self):
        """停止DNN数据采集"""
        proc = self.processes.get('dnn_dataset')
        if proc:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except Exception:
                pass
            self.processes.pop('dnn_dataset', None)
        subprocess.run("pkill -f collect_fusion_dataset.py 2>/dev/null", shell=True)
        self.log("[DNN] 数据采集已停止")

    def start_dnn_refiner(self):
        """启动DNN融合优化节点"""
        if self.processes.get('dnn_refiner') and self.processes['dnn_refiner'].poll() is None:
            self.log("[DNN] 融合优化已在运行")
            return

        model_path = os.path.expanduser(self.dnn_model_var.get().strip())
        if not model_path:
            self.log("[DNN] 模型路径为空")
            return

        cmd = (
            "cd ~/vrx_ws && source install/setup.bash && "
            f"python3 ~/vrx_ws/zihao_env/scripts/dnn_fusion_refiner.py "
            f"--model {model_path} --history 3"
        )
        try:
            proc = subprocess.Popen(
                cmd, shell=True, executable='/bin/bash',
                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                preexec_fn=os.setsid
            )
            self.processes['dnn_refiner'] = proc
            self.log("[DNN] 融合优化已启动")
        except Exception as e:
            self.log(f"[DNN] 启动失败: {e}")

    def stop_dnn_refiner(self):
        """停止DNN融合优化节点"""
        proc = self.processes.get('dnn_refiner')
        if proc:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except Exception:
                pass
            self.processes.pop('dnn_refiner', None)
        subprocess.run("pkill -f dnn_fusion_refiner.py 2>/dev/null", shell=True)
        self.log("[DNN] 融合优化已停止")

    def start_video_input(self):
        """启动真实视频输入发布"""
        if self.processes.get('video_input') and self.processes['video_input'].poll() is None:
            self.log("[视频] 输入发布已在运行")
            return

        video_path = os.path.expanduser(self.video_path_var.get().strip())
        if not video_path:
            self.log("[视频] 请输入视频路径")
            return

        topic = self.video_topic_var.get().strip() or "/mass/real_video/image_raw"
        fps = self.video_fps_var.get().strip() or "15"
        frame_id = self.video_frame_id_var.get().strip() or "camera"
        loop_flag = "--loop" if self.video_loop_var.get() else ""

        cmd = (
            "cd ~/vrx_ws && source install/setup.bash && "
            f"python3 ~/vrx_ws/zihao_env/scripts/video_input_publisher.py "
            f"--video {video_path} --topic {topic} --fps {fps} {loop_flag} --frame-id {frame_id}"
        )
        try:
            proc = subprocess.Popen(
                cmd, shell=True, executable='/bin/bash',
                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                preexec_fn=os.setsid
            )
            self.processes['video_input'] = proc
            self.log("[视频] 真实视频输入已启动")
        except Exception as e:
            self.log(f"[视频] 启动失败: {e}")

    def stop_video_input(self):
        """停止真实视频输入发布"""
        proc = self.processes.get('video_input')
        if proc:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except Exception:
                pass
            self.processes.pop('video_input', None)
        subprocess.run("pkill -f video_input_publisher.py 2>/dev/null", shell=True)
        self.log("[视频] 真实视频输入已停止")
    
    def start_perception_system(self):
        """一键启动感知系统"""
        if 'perception_system' in self.processes and self.processes['perception_system'].poll() is None:
            self.log("[系统] 感知系统已在运行")
            return

        self.log("[系统] 正在启动MASS感知系统...")
        
        # 启动所有节点
        threading.Thread(target=self._start_all_nodes, daemon=True).start()
    
    def _start_all_nodes(self):
        """在后台启动所有节点"""
        try:
            # 启动命令
            cmd = self._build_launch_cmd()
            
            process = subprocess.Popen(
                cmd,
                shell=True,
                executable='/bin/bash',
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                preexec_fn=os.setsid
            )
            
            self.processes['perception_system'] = process
            self.simulation_running = True
            
            self.root.after(0, lambda: self.log("[系统] 感知系统已启动"))

            if self.dnn_refiner_var.get():
                self.start_dnn_refiner()
            
        except Exception as e:
            self.root.after(0, lambda: self.log(f"[错误] 启动失败: {e}"))
    
    def _get_weather_code(self):
        """获取天气代码"""
        weather_map = {
            "CLEAR": 0, "LIGHT_FOG": 1, "DENSE_FOG": 2,
            "RAIN": 3, "HEAVY_RAIN": 4, "SNOW": 5
        }
        return weather_map.get(self.weather_var.get(), 0)

    def _build_launch_cmd(self):
        """构建一键启动命令"""
        args = {
            "grid_width": self.grid_width_var.get(),
            "grid_height": self.grid_height_var.get(),
            "grid_resolution": self.grid_resolution_var.get(),
            "local_map_forward": self.local_map_forward_var.get(),
            "local_map_backward": self.local_map_backward_var.get(),
            "local_map_half_width": self.local_map_half_width_var.get(),
            "local_map_resolution": self.local_map_resolution_var.get(),
            "local_map_radius": self.local_map_radius_var.get(),
            "max_lidar_rate": self.max_lidar_rate_var.get(),
            "max_scan_rate": self.max_scan_rate_var.get(),
            "weather_condition": self._get_weather_code(),
            "sea_state": self.sea_state_var.get(),
            "bandwidth_limit": self.bandwidth_var.get(),
            "fusion_update_rate": self.fusion_rate_var.get(),
            "algorithm_level": self.algorithm_level_var.get(),
            "confirmation_threshold": self.confirm_var.get(),
            "loss_threshold": self.loss_var.get(),
            "max_cells": self.max_cells_var.get(),
            "max_targets": self.max_targets_var.get(),
            "value_threshold": self.value_threshold_var.get(),
            "compression_update_rate": self.compression_rate_var.get(),
            "use_incremental": "true" if self.use_incremental_var.get() else "false",
            "compression_level": self.compression_level_var.get(),
        }

        arg_str = " ".join([f"{k}:={v}" for k, v in args.items() if v != ""])

        cmd = (
            "cd ~/vrx_ws && source install/setup.bash && "
            "ros2 launch mass_perception mass_perception.launch.py "
            f"{arg_str}"
        )
        return cmd

    def _build_node_cmd(self, node_name):
        """构建单节点启动命令"""
        params = {}
        if node_name == "sensor_fusion_node":
            params = {
                "grid_width": self.grid_width_var.get(),
                "grid_height": self.grid_height_var.get(),
                "grid_resolution": self.grid_resolution_var.get(),
                "origin_x": "-100.0",
                "origin_y": "-100.0",
                "update_rate": self.fusion_rate_var.get(),
                "weather_condition": self._get_weather_code(),
                "sea_state": self.sea_state_var.get(),
                "algorithm_level": self.algorithm_level_var.get(),
                "local_map_forward": self.local_map_forward_var.get(),
                "local_map_backward": self.local_map_backward_var.get(),
                "local_map_half_width": self.local_map_half_width_var.get(),
                "local_map_resolution": self.local_map_resolution_var.get(),
                "local_map_radius": self.local_map_radius_var.get(),
                "max_lidar_rate": self.max_lidar_rate_var.get(),
                "max_scan_rate": self.max_scan_rate_var.get(),
            }
        elif node_name == "target_identification_node":
            params = {
                "confirmation_threshold": self.confirm_var.get(),
                "loss_threshold": self.loss_var.get(),
                "grid_resolution": self.grid_resolution_var.get(),
                "update_rate": self.fusion_rate_var.get(),
                "algorithm_level": self.algorithm_level_var.get(),
            }
        elif node_name == "data_compression_node":
            params = {
                "max_cells": self.max_cells_var.get(),
                "max_targets": self.max_targets_var.get(),
                "value_threshold": self.value_threshold_var.get(),
                "bandwidth_limit": self.bandwidth_var.get(),
                "update_rate": self.compression_rate_var.get(),
                "use_incremental": "true" if self.use_incremental_var.get() else "false",
                "compression_level": self.compression_level_var.get(),
            }
        elif node_name == "grid_map_node":
            params = {
                "grid_width": self.grid_width_var.get(),
                "grid_height": self.grid_height_var.get(),
                "grid_resolution": self.grid_resolution_var.get(),
                "origin_x": "-100.0",
                "origin_y": "-100.0",
                "publish_rate": "5.0",
            }

        param_str = ""
        if params:
            param_str = " --ros-args " + " ".join(
                [f"-p {k}:={v}" for k, v in params.items() if v != ""]
            )

        cmd = (
            "cd ~/vrx_ws && source install/setup.bash && "
            f"ros2 run mass_perception {node_name}{param_str}"
        )
        return cmd
    
    def stop_all_nodes(self):
        """停止所有节点"""
        self.log("[系统] 正在停止所有节点...")
        
        for name, proc in list(self.processes.items()):
            if name == 'vrx_sim':
                continue
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                self.log(f"[系统] 已停止: {name}")
            except:
                pass
            self.processes.pop(name, None)
        
        self.simulation_running = False
        
        # 额外清理
        subprocess.run(
            "pkill -f 'mass_perception' 2>/dev/null",
            shell=True
        )
        subprocess.run(
            "pkill -f 'dnn_fusion_refiner.py' 2>/dev/null",
            shell=True
        )
        subprocess.run(
            "pkill -f 'collect_fusion_dataset.py' 2>/dev/null",
            shell=True
        )
        
        self.log("[系统] 所有节点已停止")
    
    def start_sensor_fusion(self):
        """启动传感器融合节点"""
        self._start_single_node("sensor_fusion_node", "传感器融合")
    
    def start_grid_map(self):
        """启动栅格地图节点"""
        self._start_single_node("grid_map_node", "栅格地图")
    
    def start_target_identification(self):
        """启动目标辨识节点"""
        self._start_single_node("target_identification_node", "目标辨识")
    
    def start_data_compression(self):
        """启动数据压缩节点"""
        self._start_single_node("data_compression_node", "数据压缩")
    
    def _start_single_node(self, node_name, display_name):
        """启动单个节点"""
        self.log(f"[系统] 正在启动{display_name}节点...")
        cmd = self._build_node_cmd(node_name)
        
        try:
            process = subprocess.Popen(
                cmd,
                shell=True,
                executable='/bin/bash',
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                preexec_fn=os.setsid
            )
            
            self.processes[node_name] = process
            self.log(f"[系统] {display_name}节点已启动")
            
        except Exception as e:
            self.log(f"[错误] 启动{display_name}失败: {e}")
    
    def apply_environment(self):
        """应用环境设置"""
        weather = self.weather_var.get()
        sea_state = self.sea_state_var.get()
        
        self.log(f"[环境] 天气: {weather}, 海况: {sea_state}级")
        if 'perception_system' in self.processes and self.processes['perception_system'].poll() is None:
            if messagebox.askyesno("环境设置",
                                   "环境条件已更新。\n是否立即重启感知系统以应用新设置？"):
                self.stop_all_nodes()
                self.start_perception_system()
        else:
            messagebox.showinfo("环境设置",
                               f"环境条件已更新:\n天气: {weather}\n海况: {sea_state}级\n\n下次启动时生效")

    def apply_algorithm_settings(self):
        """应用算法参数（需要重启生效）"""
        self.log("[参数] 算法参数已更新")
        if 'perception_system' in self.processes and self.processes['perception_system'].poll() is None:
            if messagebox.askyesno("算法参数",
                                   "算法参数已更新。\n是否立即重启感知系统以应用新参数？"):
                self.stop_all_nodes()
                self.start_perception_system()
        else:
            messagebox.showinfo("算法参数",
                                "算法参数已更新。\n请在下次启动时生效，或手动重启单节点。")

    def update_stats(self):
        """更新统计信息"""
        if not self.running:
            return

        if self.ros_available and self.ros_node:
            with self.ros_lock:
                snapshot = dict(self.ros_state)
            self._render_stats(snapshot)
        else:
            # CLI 回退
            future = self.executor.submit(self._collect_stats_cli)

            def process_result():
                try:
                    snapshot = future.result(timeout=3)
                    if snapshot:
                        self._render_stats(snapshot)
                except Exception:
                    pass

            self.root.after(100, process_result)

        self.root.after(1500, self.update_stats)

    def _collect_stats_cli(self):
        snapshot = {
            "fusion_uncertainty": None,
            "target_stats_raw": None,
            "compression_stats_raw": None,
            "grid_stats": None,
        }

        fusion_out = self._run_cmd(
            self._ros_cmd("timeout 1.5 ros2 topic echo /mass/fusion_uncertainty --field data --once 2>/dev/null"),
            timeout=2
        )
        m = re.search(r"([\\d.\\-]+)", fusion_out)
        if m:
            try:
                snapshot["fusion_uncertainty"] = float(m.group(1))
            except Exception:
                pass

        target_out = self._run_cmd(
            self._ros_cmd("timeout 1.5 ros2 topic echo /mass/target_stats --field data --once 2>/dev/null"),
            timeout=2
        )
        if target_out:
            snapshot["target_stats_raw"] = target_out

        comp_out = self._run_cmd(
            self._ros_cmd("timeout 1.5 ros2 topic echo /mass/compression_stats --field data --once 2>/dev/null"),
            timeout=2
        )
        if comp_out:
            snapshot["compression_stats_raw"] = comp_out

        return snapshot

    def _render_stats(self, snapshot):
        """渲染统计面板"""
        # 解析目标统计
        confirmed = candidates = waves = total = "--"
        target_raw = snapshot.get("target_stats_raw") or ""
        m = re.search(r"Confirmed=(\\d+)", target_raw)
        if m:
            confirmed = m.group(1)
        m = re.search(r"Candidates=(\\d+)", target_raw)
        if m:
            candidates = m.group(1)
        m = re.search(r"Waves=(\\d+)", target_raw)
        if m:
            waves = m.group(1)
        m = re.search(r"Total=(\\d+)", target_raw)
        if m:
            total = m.group(1)

        # 压缩统计
        compression_ratio = "--"
        bytes_size = "--"
        comp_raw = snapshot.get("compression_stats_raw") or ""
        m = re.search(r"Ratio=([\\d.]+)%", comp_raw)
        if m:
            compression_ratio = f"{m.group(1)} %"
        m = re.search(r"Bytes=(\\d+)", comp_raw)
        if m:
            bytes_size = m.group(1)

        # 融合不确定性
        uncertainty = snapshot.get("fusion_uncertainty")
        uncertainty_str = "--"
        if uncertainty is not None:
            uncertainty_str = f"{uncertainty:.3f}"

        # 栅格统计
        grid = snapshot.get("grid_stats") or {}
        high = grid.get("high", "--")
        medium = grid.get("medium", "--")
        unknown = grid.get("unknown", "--")
        total_cells = grid.get("total", None)
        if total_cells:
            high = f"{high} ({high * 100.0 / total_cells:.1f}%)"
            medium = f"{medium} ({medium * 100.0 / total_cells:.1f}%)"
            unknown = f"{unknown} ({unknown * 100.0 / total_cells:.1f}%)"

        text = f"""
╔══════════════════════════════════════════╗
║     MASS 多源协同感知系统 - 统计面板      ║
╠══════════════════════════════════════════╣
║ 栅格地图:                                 ║
║   - 高风险区域: {high:<26}║
║   - 中风险区域: {medium:<26}║
║   - 未知区域: {unknown:<28}║
║   - 平均不确定性: {uncertainty_str:<21}║
╠══════════════════════════════════════════╣
║ 目标检测:                                 ║
║   - 确认目标: {confirmed:<28}║
║   - 候选目标: {candidates:<28}║
║   - 海浪干扰: {waves:<28}║
║   - 总目标数: {total:<28}║
╠══════════════════════════════════════════╣
║ 数据压缩:                                 ║
║   - 压缩率: {compression_ratio:<28}║
║   - 数据包大小: {bytes_size:<25}║
╚══════════════════════════════════════════╝
"""

        self.stats_text.config(state='normal')
        self.stats_text.delete('1.0', 'end')
        self.stats_text.insert('1.0', text)
        self.stats_text.config(state='disabled')

        self._render_grid_canvas(snapshot)

    def _render_grid_canvas(self, snapshot):
        if not hasattr(self, "grid_canvas"):
            return

        grid = snapshot.get("grid_local")
        source = snapshot.get("grid_source") or "--"
        if not grid:
            self.grid_canvas.delete("all")
            self.grid_canvas.create_text(
                130, 130, text="无数据", fill="#666666", font=('SimHei', 10)
            )
            self.grid_canvas_info.config(text=f"来源: {source}")
            return

        width = int(grid.get("width") or 0)
        height = int(grid.get("height") or 0)
        data = grid.get("data") or []
        if width <= 0 or height <= 0 or len(data) < width * height:
            return

        canvas_w = int(self.grid_canvas["width"])
        canvas_h = int(self.grid_canvas["height"])
        stride = max(1, width // canvas_w, height // canvas_h)
        cell_w = max(1, canvas_w // max(1, width // stride))
        cell_h = max(1, canvas_h // max(1, height // stride))

        def color_for(v):
            if v < 0:
                return "#444444"
            if v >= 70:
                return "#ff3333"
            if v >= 40:
                return "#ff9933"
            if v >= 20:
                return "#ffee66"
            return "#33cc66"

        self.grid_canvas.delete("all")
        for r in range(0, height, stride):
            for c in range(0, width, stride):
                block_vals = []
                for rr in range(r, min(height, r + stride)):
                    base = rr * width
                    for cc in range(c, min(width, c + stride)):
                        block_vals.append(data[base + cc])
                if not block_vals:
                    continue
                v = int(round(sum(block_vals) / len(block_vals)))
                x0 = (c // stride) * cell_w
                y0 = (r // stride) * cell_h
                x1 = x0 + cell_w
                y1 = y0 + cell_h
                self.grid_canvas.create_rectangle(
                    x0, y0, x1, y1,
                    fill=color_for(v),
                    outline="#222222"
                )

        # 画图例
        legend = [
            ("高风险", "#ff3333"),
            ("中风险", "#ff9933"),
            ("低风险", "#ffee66"),
            ("安全", "#33cc66"),
            ("未知", "#444444"),
        ]
        lx = canvas_w - 90
        ly = 6
        for name, color in legend:
            self.grid_canvas.create_rectangle(lx, ly, lx + 12, ly + 12, fill=color, outline="#111111")
            self.grid_canvas.create_text(lx + 16, ly + 6, anchor="w",
                                         text=name, fill="#dddddd", font=('SimHei', 9))
            ly += 16

        age = None
        last_time = snapshot.get("last_grid_time")
        if last_time:
            age = max(0.0, time.time() - last_time)
        fps = snapshot.get("grid_fps")
        res = grid.get("resolution")
        info_parts = [f"来源: {source}", f"{width}x{height}"]
        if res:
            info_parts.append(f"{res:.1f}m")
        if age is not None:
            info_parts.append(f"{age:.1f}s")
        if fps:
            info_parts.append(f"{fps:.1f}Hz")
        self.grid_canvas_info.config(text="  |  ".join(info_parts))
    
    def update_status(self):
        """更新状态显示"""
        if not self.running:
            return
        
        # 检查节点状态
        def check_nodes():
            try:
                nodes = self._run_cmd(self._ros_cmd("ros2 node list 2>/dev/null"), timeout=2)
                topics = self._run_cmd(self._ros_cmd("ros2 topic list 2>/dev/null"), timeout=2)
                return nodes, topics
            except:
                return "", ""
        
        future = self.executor.submit(check_nodes)
        
        def process_result():
            try:
                nodes, topics = future.result(timeout=3)

                node_mapping = {
                    'sensor_fusion': ['sensor_fusion', 'sensor_fusion_node'],
                    'target_identification': ['target_identification', 'target_identification_node'],
                    'data_compression': ['data_compression', 'data_compression_node'],
                    'grid_map': ['grid_map', 'grid_map_node'],
                    'dnn_refiner': ['dnn_fusion_refiner', 'fusion_refiner_node'],
                }

                for key, names in node_mapping.items():
                    if key in self.status_labels:
                        running = any(n in nodes for n in names)
                        if running:
                            self.status_labels[key].config(
                                text="🟢 运行中", fg='#00ff00')
                        else:
                            self.status_labels[key].config(
                                text="⚫ 未启动", fg='#666666')

                # 传感器话题
                sensors = {
                    "gps": ["/wamv/sensors/gps/gps/fix"],
                    "imu": ["/wamv/sensors/imu/imu/data"],
                    "lidar": [
                        "/wamv/sensors/lidars/lidar_wamv_sensor/scan",
                        "/wamv/sensors/lidars/lidar_wamv_sensor/points",
                        "/wamv/sensors/lidars/lidar_wamv_sensor/scan/points",
                    ],
                    "camera": ["/wamv/sensors/cameras/front_left_camera_sensor/image_raw"],
                }
                for key, topics_list in sensors.items():
                    if key in self.sensor_labels:
                        if any(t in topics for t in topics_list):
                            self.sensor_labels[key].config(text="✓", fg='#00ff88')
                        else:
                            self.sensor_labels[key].config(text="--", fg='#666666')

                # ROS监控状态
                if self.ros_available:
                    if nodes.strip():
                        self.ros_status_label.config(text="🟢 rclpy", fg='#00ff88')
                    else:
                        self.ros_status_label.config(text="⚫ rclpy", fg='#666666')
                else:
                    self.ros_status_label.config(text="CLI", fg='#ffaa00')
            except:
                pass
        
        self.root.after(100, process_result)
        
        # 每2秒更新一次
        self.root.after(2000, self.update_status)
    
    def on_closing(self):
        """关闭窗口时的处理"""
        self.running = False
        self.stop_all_nodes()
        if self.ros_available:
            try:
                if self.ros_node:
                    self.ros_node.destroy_node()
            except Exception:
                pass
            try:
                rclpy.shutdown()
            except Exception:
                pass
        self.executor.shutdown(wait=False)
        self.root.destroy()


def main():
    root = tk.Tk()
    app = MASSPerceptionPanel(root)
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    root.mainloop()


if __name__ == "__main__":
    main()
