#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX 测试控制面板 - 使用 rclpy 直接订阅
"""

import tkinter as tk
from tkinter import scrolledtext
import threading
import time
import math
from datetime import datetime

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String
from sensor_msgs.msg import NavSatFix, Imu, PointCloud2, Image
from geometry_msgs.msg import PoseStamped


class VRXNode(Node):
    """ROS2 节点"""
    def __init__(self):
        super().__init__('vrx_test_panel')
        
        # 数据
        self.boat = {'x': 0, 'y': 0, 'yaw': 0}
        self.sensors = {'gps': False, 'imu': False, 'lidar': False, 'cam': False}
        self.sensor_times = {}
        self.targets = {}
        self.tracks = {}
        
        # 发布推力
        self.left_pub = self.create_publisher(Float64, '/wamv/thrusters/left/thrust', 10)
        self.right_pub = self.create_publisher(Float64, '/wamv/thrusters/right/thrust', 10)
        
        # 订阅船位置
        self.pose_sub = self.create_subscription(
            PoseStamped, '/wamv/pose', self._pose_cb, 10)
        
        # 订阅传感器
        self.gps_sub = self.create_subscription(
            NavSatFix, '/wamv/sensors/gps/gps/fix', 
            lambda m: self._sensor_cb('gps'), 10)
        self.imu_sub = self.create_subscription(
            Imu, '/wamv/sensors/imu/imu/data',
            lambda m: self._sensor_cb('imu'), 10)
        self.lidar_sub = self.create_subscription(
            PointCloud2, '/wamv/sensors/lidars/lidar_wamv_sensor/points',
            lambda m: self._sensor_cb('lidar'), 10)
        self.cam_sub = self.create_subscription(
            Image, '/wamv/sensors/cameras/front_left_camera_sensor/image_raw',
            lambda m: self._sensor_cb('cam'), 10)
        
        # 订阅目标和跟踪
        self.gt_sub = self.create_subscription(
            String, '/gt/targets', self._gt_cb, 10)
        self.track_sub = self.create_subscription(
            String, '/tracker/targets', self._track_cb, 10)
        
        self.get_logger().info('VRX Test Panel Node started')
    
    def _pose_cb(self, msg):
        self.boat['x'] = msg.pose.position.x
        self.boat['y'] = msg.pose.position.y
        # 从四元数计算 yaw
        q = msg.pose.orientation
        siny = 2 * (q.w * q.z + q.x * q.y)
        cosy = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.boat['yaw'] = math.degrees(math.atan2(siny, cosy))
    
    def _sensor_cb(self, name):
        self.sensor_times[name] = time.time()
        self.sensors[name] = True
    
    def _gt_cb(self, msg):
        import json
        try:
            data = json.loads(msg.data)
            for t in data.get('targets', []):
                w = t.get('world', {})
                self.targets[t['id']] = {'x': w.get('x', 0), 'y': w.get('y', 0)}
        except: pass
    
    def _track_cb(self, msg):
        import json
        try:
            data = json.loads(msg.data)
            self.tracks.clear()
            for t in data.get('tracks', []):
                self.tracks[t['track_id']] = {'x': t.get('x', 0), 'y': t.get('y', 0)}
        except: pass
    
    def send_thrust(self, left, right):
        lmsg = Float64()
        lmsg.data = float(left)
        rmsg = Float64()
        rmsg.data = float(right)
        self.left_pub.publish(lmsg)
        self.right_pub.publish(rmsg)
    
    def check_sensors(self):
        """检查传感器是否超时"""
        now = time.time()
        for k in self.sensors:
            if k in self.sensor_times:
                if now - self.sensor_times[k] > 2.0:
                    self.sensors[k] = False


class VRXTestPanel:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.root.title("🚢 VRX 测试控制面板")
        self.root.geometry("900x600")
        self.root.configure(bg='#1e1e2e')
        
        self.running = True
        self.scale = 2.0
        self.offset = [0, 0]
        
        self.build_ui()
        self.start_loop()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
    
    def build_ui(self):
        # 顶部标题
        top = tk.Frame(self.root, bg='#1e1e2e')
        top.pack(fill='x', padx=10, pady=5)
        tk.Label(top, text="🚢 VRX 测试控制面板 (rclpy版)", font=('Arial', 14, 'bold'),
                bg='#1e1e2e', fg='#89b4fa').pack(side='left')
        self.status = tk.Label(top, text="● ROS2已连接", bg='#1e1e2e', fg='#a6e3a1')
        self.status.pack(side='right')
        
        # 主区域
        main = tk.Frame(self.root, bg='#1e1e2e')
        main.pack(fill='both', expand=True, padx=5, pady=5)
        
        # 左侧控制
        left = tk.Frame(main, bg='#313244', width=250)
        left.pack(side='left', fill='y', padx=5)
        left.pack_propagate(False)
        
        # 船控制
        tk.Label(left, text="🚤 船只控制", font=('Arial', 12, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=10)
        
        # 方向按钮
        btns = tk.Frame(left, bg='#313244')
        btns.pack(pady=10)
        
        tk.Button(btns, text="⬆️ 前进", bg='#a6e3a1', fg='black', width=12, height=2,
                 font=('Arial', 11, 'bold'),
                 command=lambda: self.move(500, 500)).grid(row=0, column=1, pady=5)
        tk.Button(btns, text="↩️ 左转", bg='#89b4fa', fg='white', width=8, height=2,
                 command=lambda: self.move(-300, 300)).grid(row=1, column=0, padx=5)
        tk.Button(btns, text="⏹ 停", bg='#f38ba8', fg='white', width=8, height=2,
                 font=('Arial', 11, 'bold'),
                 command=lambda: self.move(0, 0)).grid(row=1, column=1)
        tk.Button(btns, text="↪️ 右转", bg='#89b4fa', fg='white', width=8, height=2,
                 command=lambda: self.move(300, -300)).grid(row=1, column=2, padx=5)
        tk.Button(btns, text="⬇️ 后退", bg='#fab387', fg='black', width=12, height=2,
                 command=lambda: self.move(-300, -300)).grid(row=2, column=1, pady=5)
        
        # 推力滑块
        tk.Label(left, text="推力值:", bg='#313244', fg='white').pack(pady=5)
        self.thrust_var = tk.IntVar(value=500)
        tk.Scale(left, from_=0, to=1000, orient='horizontal', variable=self.thrust_var,
                bg='#313244', fg='white', highlightthickness=0, length=200).pack()
        
        # 分隔线
        tk.Frame(left, bg='#89b4fa', height=2).pack(fill='x', padx=10, pady=15)
        
        # 传感器状态
        tk.Label(left, text="📡 传感器状态", font=('Arial', 12, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=5)
        
        self.sens_lbl = {}
        for k, n in [('gps', 'GPS'), ('imu', 'IMU'), ('lidar', 'LiDAR'), ('cam', '相机')]:
            f = tk.Frame(left, bg='#313244')
            f.pack(fill='x', padx=20, pady=3)
            tk.Label(f, text=n, bg='#313244', fg='white', width=10, anchor='w').pack(side='left')
            self.sens_lbl[k] = tk.Label(f, text="--", bg='#313244', fg='#6c7086', font=('Arial', 11, 'bold'))
            self.sens_lbl[k].pack(side='right')
        
        # 统计
        tk.Frame(left, bg='#89b4fa', height=2).pack(fill='x', padx=10, pady=15)
        tk.Label(left, text="📊 统计", font=('Arial', 12, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=5)
        
        self.stat_lbl = {}
        for k, n in [('tgt', '目标数'), ('trk', '跟踪数')]:
            f = tk.Frame(left, bg='#313244')
            f.pack(fill='x', padx=20, pady=3)
            tk.Label(f, text=n, bg='#313244', fg='white', width=10, anchor='w').pack(side='left')
            self.stat_lbl[k] = tk.Label(f, text="0", bg='#313244', fg='#a6e3a1', font=('Arial', 11))
            self.stat_lbl[k].pack(side='right')
        
        # 中间画布
        center = tk.Frame(main, bg='#11111b')
        center.pack(side='left', fill='both', expand=True, padx=5)
        
        tk.Label(center, text="📍 态势图", bg='#11111b', fg='#89b4fa').pack(pady=3)
        
        self.canvas = tk.Canvas(center, bg='#11111b', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)
        
        # 右侧信息
        right = tk.Frame(main, bg='#313244', width=180)
        right.pack(side='right', fill='y', padx=5)
        right.pack_propagate(False)
        
        tk.Label(right, text="🚢 船只状态", font=('Arial', 12, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=10)
        
        self.pose_lbl = {}
        for k, n in [('x', 'X位置'), ('y', 'Y位置'), ('yaw', '航向')]:
            f = tk.Frame(right, bg='#313244')
            f.pack(fill='x', padx=10, pady=3)
            tk.Label(f, text=n, bg='#313244', fg='white', width=6, anchor='w').pack(side='left')
            self.pose_lbl[k] = tk.Label(f, text="0", bg='#313244', fg='#a6e3a1', font=('Arial', 10))
            self.pose_lbl[k].pack(side='right')
        
        # 目标列表
        tk.Label(right, text="📋 目标列表", font=('Arial', 11, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=10)
        
        self.tgt_list = tk.Listbox(right, bg='#1e1e2e', fg='#a6e3a1',
                                   font=('Consolas', 9), height=12)
        self.tgt_list.pack(fill='both', expand=True, padx=10, pady=5)
        
        # 日志
        tk.Label(right, text="📜 日志", font=('Arial', 11, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=5)
        self.log = scrolledtext.ScrolledText(right, height=5, bg='#1e1e2e', fg='#a6e3a1',
                                             font=('Consolas', 8), width=20)
        self.log.pack(fill='x', padx=10, pady=5)
    
    def move(self, left, right):
        self.node.send_thrust(left, right)
        self.log_msg(f"推力: L={left} R={right}")
    
    def log_msg(self, msg):
        self.log.insert('end', f"{datetime.now().strftime('%H:%M:%S')} {msg}\n")
        self.log.see('end')
    
    def start_loop(self):
        self.ui_loop()
    
    def ui_loop(self):
        if not self.running:
            return
        
        # 检查传感器超时
        self.node.check_sensors()
        
        # 更新界面
        self.update_labels()
        self.draw()
        
        self.root.after(100, self.ui_loop)
    
    def update_labels(self):
        # 船位置
        self.pose_lbl['x'].config(text=f"{self.node.boat['x']:.1f}m")
        self.pose_lbl['y'].config(text=f"{self.node.boat['y']:.1f}m")
        self.pose_lbl['yaw'].config(text=f"{self.node.boat['yaw']:.0f}°")
        
        # 传感器状态
        for k, lbl in self.sens_lbl.items():
            if self.node.sensors.get(k):
                lbl.config(text="✓ 正常", fg='#a6e3a1')
            else:
                lbl.config(text="✗ 无信号", fg='#f38ba8')
        
        # 统计
        self.stat_lbl['tgt'].config(text=str(len(self.node.targets)))
        self.stat_lbl['trk'].config(text=str(len(self.node.tracks)))
        
        # 目标列表
        self.tgt_list.delete(0, tk.END)
        bx, by = self.node.boat['x'], self.node.boat['y']
        for tid, t in list(self.node.targets.items())[:10]:
            d = math.sqrt((t['x'] - bx)**2 + (t['y'] - by)**2)
            self.tgt_list.insert(tk.END, f"{tid[:8]} D={d:.0f}m")
    
    def draw(self):
        self.canvas.delete('all')
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w < 10:
            return
        
        cx, cy = w/2, h/2
        bx, by = self.node.boat['x'], self.node.boat['y']
        
        # 网格
        g = 50 * self.scale
        for i in range(-10, 11):
            x = cx + i * g
            y = cy + i * g
            self.canvas.create_line(x, 0, x, h, fill='#313244')
            self.canvas.create_line(0, y, w, y, fill='#313244')
        
        # 检测范围圈
        for r, c in [(100, '#45475a'), (200, '#313244')]:
            r_px = r * self.scale
            self.canvas.create_oval(cx - r_px, cy - r_px, cx + r_px, cy + r_px,
                                   outline=c, dash=(4, 4))
        
        # 目标 (黄色)
        for tid, t in self.node.targets.items():
            dx = (t['x'] - bx) * self.scale
            dy = -(t['y'] - by) * self.scale
            x, y = cx + dx, cy + dy
            self.canvas.create_oval(x-6, y-6, x+6, y+6, fill='#f9e2af', outline='#fab387')
            self.canvas.create_text(x, y-12, text=tid[:4], fill='#f9e2af', font=('Arial', 8))
        
        # 跟踪 (蓝色)
        for tid, t in self.node.tracks.items():
            dx = (t['x'] - bx) * self.scale
            dy = -(t['y'] - by) * self.scale
            x, y = cx + dx, cy + dy
            self.canvas.create_oval(x-8, y-8, x+8, y+8, outline='#89b4fa', width=2)
        
        # 船 (绿色三角)
        yaw_rad = math.radians(self.node.boat['yaw'])
        pts = []
        for angle in [0, 140, 180, 220]:
            a = yaw_rad + math.radians(angle)
            r = 12 if angle == 0 else 8
            pts.extend([cx + r * math.cos(a), cy - r * math.sin(a)])
        self.canvas.create_polygon(pts, fill='#a6e3a1', outline='#94e2d5')
        
        # 图例
        self.canvas.create_text(10, 10, anchor='nw', fill='#a6e3a1', text="▲ WAM-V")
        self.canvas.create_text(10, 25, anchor='nw', fill='#f9e2af', text="● 真值目标")
        self.canvas.create_text(10, 40, anchor='nw', fill='#89b4fa', text="○ 跟踪结果")
    
    def close(self):
        self.running = False
        self.root.destroy()


def main():
    rclpy.init()
    node = VRXNode()
    
    # 在单独线程运行 ROS2 spin
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    
    # 运行 Tkinter
    root = tk.Tk()
    panel = VRXTestPanel(root, node)
    
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
