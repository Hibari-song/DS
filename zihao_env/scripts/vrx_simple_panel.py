#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX 简洁控制面板
"""

import tkinter as tk
from tkinter import scrolledtext
import subprocess
import threading
import time
import re
import os
import signal
from datetime import datetime
from pathlib import Path
import math

class VRXSimplePanel:
    def __init__(self, root):
        self.root = root
        self.root.title("🚢 VRX 控制面板")
        self.root.geometry("1200x750")
        self.root.configure(bg='#1e1e2e')
        
        self.scripts = Path(os.path.expanduser("~/vrx_ws/zihao_env/scripts"))
        self.running = True
        
        # 数据
        self.boat = {'x': 0, 'y': 0, 'yaw': 0}
        self.targets = {}
        self.tracks = {}
        self.sensors = {'gps': False, 'imu': False, 'lidar': False}

        # MASS 感知
        self.mass_proc = None
        self.mass_last_fetch = 0
        self.mass_stats = {
            'uncertainty': None,
            'confirmed': 0,
            'candidates': 0,
            'waves': 0,
            'ratio': None,
            'bytes': None,
        }
        
        # 视图
        self.scale = 2.0
        self.offset = [0, 0]
        self.drag = None
        
        # 推力
        self.left_t = tk.DoubleVar(value=0)
        self.right_t = tk.DoubleVar(value=0)
        self.num_tgt = tk.IntVar(value=5)
        
        self.build_ui()
        self.start_loop()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
    
    def build_ui(self):
        # 顶部
        top = tk.Frame(self.root, bg='#1e1e2e')
        top.pack(fill='x', padx=10, pady=5)
        tk.Label(top, text="🚢 VRX 仿真控制面板", font=('Arial', 16, 'bold'), 
                bg='#1e1e2e', fg='#89b4fa').pack(side='left')
        self.status = tk.Label(top, text="● VRX运行中", bg='#1e1e2e', fg='#a6e3a1')
        self.status.pack(side='right')
        
        # 主区域
        main = tk.Frame(self.root, bg='#1e1e2e')
        main.pack(fill='both', expand=True, padx=5, pady=5)
        
        # 左侧控制
        left = tk.Frame(main, bg='#313244', width=280)
        left.pack(side='left', fill='y', padx=5)
        left.pack_propagate(False)
        
        # 船控制
        tk.Label(left, text="🚤 船只控制", font=('Arial', 11, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=8)
        
        # 推力
        for name, var in [("左推进器", self.left_t), ("右推进器", self.right_t)]:
            f = tk.Frame(left, bg='#313244')
            f.pack(fill='x', padx=10, pady=3)
            tk.Label(f, text=name, bg='#313244', fg='white', width=8).pack(side='left')
            tk.Scale(f, from_=-500, to=500, orient='horizontal', variable=var,
                    bg='#313244', fg='white', highlightthickness=0, length=150,
                    command=lambda v: self.thrust()).pack(side='right')
        
        # 方向按钮
        btns = tk.Frame(left, bg='#313244')
        btns.pack(fill='x', padx=10, pady=10)
        tk.Button(btns, text="⬆️前进", bg='#a6e3a1', fg='black', width=8,
                 command=lambda: self.move(300,300)).pack(side='left', padx=2)
        tk.Button(btns, text="⏹停", bg='#f38ba8', fg='white', width=6,
                 command=lambda: self.move(0,0)).pack(side='left', padx=2)
        tk.Button(btns, text="⬇️后退", bg='#fab387', fg='black', width=8,
                 command=lambda: self.move(-300,-300)).pack(side='left', padx=2)
        
        btns2 = tk.Frame(left, bg='#313244')
        btns2.pack(fill='x', padx=10)
        tk.Button(btns2, text="↩️左转", bg='#89b4fa', fg='white', width=10,
                 command=lambda: self.move(-200,200)).pack(side='left', padx=2)
        tk.Button(btns2, text="↪️右转", bg='#89b4fa', fg='white', width=10,
                 command=lambda: self.move(200,-200)).pack(side='left', padx=2)
        
        # 分隔
        tk.Frame(left, bg='#89b4fa', height=2).pack(fill='x', padx=10, pady=15)
        
        # 跟踪系统
        tk.Label(left, text="🎯 跟踪系统", font=('Arial', 11, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=5)
        
        # 模块状态
        self.spawn_st = self.module_row(left, "目标生成", self.start_spawn, self.stop_spawn)
        self.track_st = self.module_row(left, "目标跟踪", self.start_track, self.stop_track)
        
        # 目标数
        nf = tk.Frame(left, bg='#313244')
        nf.pack(fill='x', padx=10, pady=5)
        tk.Label(nf, text="目标数:", bg='#313244', fg='white').pack(side='left')
        tk.Spinbox(nf, from_=1, to=20, width=5, textvariable=self.num_tgt).pack(side='right')
        
        # 快捷
        tk.Button(left, text="🚀 启动跟踪", bg='#a6e3a1', fg='black',
                 font=('Arial', 10, 'bold'), command=self.start_all).pack(fill='x', padx=10, pady=5)
        tk.Button(left, text="⏹️ 停止跟踪", bg='#f38ba8', fg='white',
                 font=('Arial', 10, 'bold'), command=self.stop_all).pack(fill='x', padx=10, pady=2)

        # 分隔
        tk.Frame(left, bg='#89b4fa', height=2).pack(fill='x', padx=10, pady=12)

        # 感知系统
        tk.Label(left, text="🧠 感知系统", font=('Arial', 11, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=5)
        self.mass_st = self.module_row(left, "感知", self.start_mass, self.stop_mass)
        
        # 日志
        tk.Label(left, text="📜 日志", font=('Arial', 10, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=8)
        self.log = scrolledtext.ScrolledText(left, height=8, bg='#1e1e2e', fg='#a6e3a1',
                                             font=('Consolas', 8), width=30)
        self.log.pack(fill='x', padx=10, pady=5)
        
        # 中间画布
        center = tk.Frame(main, bg='#11111b')
        center.pack(side='left', fill='both', expand=True, padx=5)
        
        tk.Label(center, text="📍 态势图 (滚轮缩放, 拖动平移)", 
                bg='#11111b', fg='#89b4fa').pack(pady=3)
        
        self.canvas = tk.Canvas(center, bg='#11111b', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)
        
        self.canvas.bind('<Button-4>', lambda e: self.zoom(1.1))
        self.canvas.bind('<Button-5>', lambda e: self.zoom(0.9))
        self.canvas.bind('<ButtonPress-1>', lambda e: setattr(self, 'drag', (e.x, e.y)))
        self.canvas.bind('<B1-Motion>', self.on_drag)
        
        # 工具栏
        tb = tk.Frame(center, bg='#11111b')
        tb.pack(fill='x', pady=3)
        tk.Button(tb, text="🔍+", command=lambda: self.zoom(1.2)).pack(side='left', padx=2)
        tk.Button(tb, text="🔍-", command=lambda: self.zoom(0.8)).pack(side='left', padx=2)
        tk.Button(tb, text="🏠重置", command=self.reset_view).pack(side='left', padx=5)
        
        # 右侧状态
        right = tk.Frame(main, bg='#313244', width=220)
        right.pack(side='right', fill='y', padx=5)
        right.pack_propagate(False)
        
        # 船状态
        tk.Label(right, text="🚢 船只状态", font=('Arial', 11, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=8)
        
        self.pose_lbl = {}
        for k, n in [('x','X位置'), ('y','Y位置'), ('yaw','航向')]:
            f = tk.Frame(right, bg='#313244')
            f.pack(fill='x', padx=10, pady=2)
            tk.Label(f, text=n, bg='#313244', fg='white', width=8).pack(side='left')
            self.pose_lbl[k] = tk.Label(f, text="0", bg='#313244', fg='#a6e3a1')
            self.pose_lbl[k].pack(side='right')
        
        # 传感器
        tk.Label(right, text="📡 传感器", font=('Arial', 11, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=8)
        
        self.sens_lbl = {}
        for k, n in [('gps','GPS'), ('imu','IMU'), ('lidar','LiDAR'), ('cam','相机')]:
            f = tk.Frame(right, bg='#313244')
            f.pack(fill='x', padx=10, pady=2)
            tk.Label(f, text=n, bg='#313244', fg='white', width=8).pack(side='left')
            self.sens_lbl[k] = tk.Label(f, text="--", bg='#313244', fg='#6c7086')
            self.sens_lbl[k].pack(side='right')
        
        # 统计
        tk.Label(right, text="📊 统计", font=('Arial', 11, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=8)
        
        self.stat_lbl = {}
        for k, n in [('tgt','目标'), ('trk','跟踪')]:
            f = tk.Frame(right, bg='#313244')
            f.pack(fill='x', padx=10, pady=2)
            tk.Label(f, text=n, bg='#313244', fg='white', width=8).pack(side='left')
            self.stat_lbl[k] = tk.Label(f, text="0", bg='#313244', fg='#a6e3a1')
            self.stat_lbl[k].pack(side='right')

        # 感知统计
        tk.Label(right, text="🧠 感知统计", font=('Arial', 11, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=8)

        self.mass_lbl = {}
        mass_items = [
            ('unc', '融合不确定'),
            ('conf', '确认目标'),
            ('cand', '候选目标'),
            ('wave', '海浪干扰'),
            ('ratio', '压缩率'),
            ('bytes', '包大小'),
        ]
        for k, n in mass_items:
            f = tk.Frame(right, bg='#313244')
            f.pack(fill='x', padx=10, pady=2)
            tk.Label(f, text=n, bg='#313244', fg='white', width=8).pack(side='left')
            self.mass_lbl[k] = tk.Label(f, text="--", bg='#313244', fg='#a6e3a1')
            self.mass_lbl[k].pack(side='right')
        
        # 目标列表
        tk.Label(right, text="📋 目标", font=('Arial', 11, 'bold'),
                bg='#313244', fg='#89b4fa').pack(pady=8)
        
        self.tgt_list = tk.Listbox(right, bg='#1e1e2e', fg='#a6e3a1', 
                                   font=('Consolas', 8), height=10)
        self.tgt_list.pack(fill='both', expand=True, padx=10, pady=5)
    
    def module_row(self, parent, name, start_fn, stop_fn):
        f = tk.Frame(parent, bg='#313244')
        f.pack(fill='x', padx=10, pady=3)
        tk.Label(f, text=name, bg='#313244', fg='white', width=8).pack(side='left')
        st = tk.Label(f, text="停止", bg='#313244', fg='#f38ba8', width=5)
        st.pack(side='left')
        tk.Button(f, text="▶", width=3, command=start_fn).pack(side='right', padx=1)
        tk.Button(f, text="■", width=3, command=stop_fn).pack(side='right', padx=1)
        return st
    
    # === 控制 ===
    
    def move(self, l, r):
        self.left_t.set(l)
        self.right_t.set(r)
        self.thrust()
    
    def thrust(self):
        l, r = self.left_t.get(), self.right_t.get()
        def send():
            subprocess.run(f"source ~/vrx_ws/install/setup.bash && "
                          f"ros2 topic pub --once /wamv/thrusters/left/thrust std_msgs/msg/Float64 '{{data: {l}}}' 2>/dev/null",
                          shell=True, executable='/bin/bash', capture_output=True)
            subprocess.run(f"source ~/vrx_ws/install/setup.bash && "
                          f"ros2 topic pub --once /wamv/thrusters/right/thrust std_msgs/msg/Float64 '{{data: {r}}}' 2>/dev/null",
                          shell=True, executable='/bin/bash', capture_output=True)
        threading.Thread(target=send, daemon=True).start()
    
    def run_bg(self, cmd):
        return subprocess.Popen(f"source ~/vrx_ws/install/setup.bash && {cmd}",
                               shell=True, executable='/bin/bash',
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    
    def start_spawn(self):
        self.run_bg(f"python3 {self.scripts}/spawn_targets.py --num {self.num_tgt.get()} --seed {int(time.time())}")
        self.spawn_st.config(text="运行", fg='#a6e3a1')
        self.log_msg("启动目标生成")
    
    def stop_spawn(self):
        subprocess.run("pkill -f spawn_targets", shell=True, stderr=subprocess.DEVNULL)
        self.spawn_st.config(text="停止", fg='#f38ba8')
        self.log_msg("停止目标生成")
    
    def start_track(self):
        self.run_bg(f"python3 {self.scripts}/target_tracker.py")
        self.track_st.config(text="运行", fg='#a6e3a1')
        self.log_msg("启动目标跟踪")
    
    def stop_track(self):
        subprocess.run("pkill -f target_tracker", shell=True, stderr=subprocess.DEVNULL)
        self.track_st.config(text="停止", fg='#f38ba8')
        self.log_msg("停止目标跟踪")

    def start_mass(self):
        if self.mass_proc and self.mass_proc.poll() is None:
            self.log_msg("感知系统已在运行")
            return
        try:
            cmd = "ros2 launch mass_perception mass_perception.launch.py"
            self.mass_proc = self.run_bg(cmd)
            self.mass_st.config(text="运行", fg='#a6e3a1')
            self.log_msg("启动MASS感知系统")
        except Exception as e:
            self.log_msg(f"启动感知失败: {e}")

    def stop_mass(self):
        if self.mass_proc:
            try:
                os.killpg(os.getpgid(self.mass_proc.pid), signal.SIGTERM)
            except Exception:
                pass
            self.mass_proc = None
        subprocess.run("pkill -f mass_perception", shell=True, stderr=subprocess.DEVNULL)
        self.mass_st.config(text="停止", fg='#f38ba8')
        self.log_msg("停止MASS感知系统")
    
    def start_all(self):
        self.log_msg("🚀 启动跟踪系统...")
        self.run_bg(f"python3 {self.scripts}/gt_publisher.py")
        self.root.after(1000, self.start_spawn)
        self.root.after(3000, self.start_track)
        self.root.after(4000, lambda: self.log_msg("✅ 系统启动完成"))
    
    def stop_all(self):
        self.stop_track()
        self.stop_spawn()
        subprocess.run("pkill -f gt_publisher", shell=True, stderr=subprocess.DEVNULL)
        self.targets.clear()
        self.tracks.clear()
        self.log_msg("✅ 系统已停止")
    
    # === 可视化 ===
    
    def draw(self):
        self.canvas.delete('all')
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w < 10: return
        
        cx, cy = w/2 + self.offset[0], h/2 + self.offset[1]
        
        # 网格
        g = 50 * self.scale
        for i in range(-15, 16):
            x, y = cx + i*g, cy + i*g
            self.canvas.create_line(x, 0, x, h, fill='#313244')
            self.canvas.create_line(0, y, w, y, fill='#313244')
        
        # 轴
        self.canvas.create_line(0, cy, w, cy, fill='#45475a', width=2)
        self.canvas.create_line(cx, 0, cx, h, fill='#45475a', width=2)
        
        # 船
        bx = cx + self.boat['x'] * self.scale
        by = cy - self.boat['y'] * self.scale
        yaw = self.boat['yaw']
        
        pts = []
        for a in [0, 140, -140]:
            r = math.radians(a + yaw)
            pts.extend([bx + 18*math.sin(r), by - 18*math.cos(r)])
        self.canvas.create_polygon(pts, fill='#a6e3a1', outline='white', width=2)
        self.canvas.create_text(bx, by+28, text="WAM-V", fill='#a6e3a1', font=('Arial', 9))
        
        # 范围圈
        for r in [100, 200]:
            rp = r * self.scale
            self.canvas.create_oval(bx-rp, by-rp, bx+rp, by+rp, outline='#45475a', dash=(3,3))
        
        # 目标
        for tid, t in self.targets.items():
            px, py = cx + t['x']*self.scale, cy - t['y']*self.scale
            self.canvas.create_oval(px-7, py-7, px+7, py+7, fill='#f9e2af', outline='white')
            self.canvas.create_text(px, py-12, text=tid[:6], fill='white', font=('Arial', 7))
        
        # 跟踪
        for tid, t in self.tracks.items():
            px, py = cx + t['x']*self.scale, cy - t['y']*self.scale
            self.canvas.create_oval(px-9, py-9, px+9, py+9, outline='#89b4fa', width=2)
        
        # 比例尺
        self.canvas.create_text(10, h-10, text=f"50m", fill='white', anchor='sw', font=('Arial', 8))
        self.canvas.create_line(10, h-20, 10+50*self.scale, h-20, fill='white', width=2)
    
    def zoom(self, f):
        self.scale = max(0.3, min(8, self.scale * f))
    
    def on_drag(self, e):
        if self.drag:
            self.offset[0] += e.x - self.drag[0]
            self.offset[1] += e.y - self.drag[1]
            self.drag = (e.x, e.y)
    
    def reset_view(self):
        self.scale, self.offset = 2.0, [0, 0]
    
    # === 数据 ===
    
    def start_loop(self):
        def loop():
            while self.running:
                self.fetch()
                time.sleep(0.2)  # 5Hz 刷新
        threading.Thread(target=loop, daemon=True).start()
        self.ui_loop()
    
    def ui_loop(self):
        if not self.running: return
        self.draw()
        self.update_labels()
        self.root.after(100, self.ui_loop)  # 10Hz UI更新
    
    def fetch(self):
        # 并行获取所有数据
        import concurrent.futures
        
        def get_boat_pose():
            try:
                r = subprocess.run("timeout 0.5 gz topic -e -t /world/sydney_regatta/dynamic_pose/info -n 1 2>/dev/null | grep -A12 'name: \"wamv\"'",
                                  shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=1)
                mx = re.search(r'position.*?x:\s*([-\d.]+)', r.stdout, re.DOTALL)
                my = re.search(r'position.*?y:\s*([-\d.]+)', r.stdout, re.DOTALL)
                mz = re.search(r'orientation.*?z:\s*([-\d.]+).*?w:\s*([-\d.]+)', r.stdout, re.DOTALL)
                if mx and my:
                    self.boat['x'] = float(mx.group(1))
                    self.boat['y'] = float(my.group(1))
                if mz:
                    z, w = float(mz.group(1)), float(mz.group(2))
                    self.boat['yaw'] = math.degrees(2 * math.atan2(z, w))
            except: pass
        
        def check_sensors():
            # 一次性检查所有话题
            try:
                r = subprocess.run("source ~/vrx_ws/install/setup.bash && ros2 topic list 2>/dev/null",
                                  shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=0.5)
                topics = r.stdout
                self.sensors['gps'] = '/wamv/sensors/gps/gps/fix' in topics
                self.sensors['imu'] = '/wamv/sensors/imu/imu/data' in topics
                self.sensors['lidar'] = '/wamv/sensors/lidars/lidar_wamv_sensor/scan' in topics
                self.sensors['cam'] = '/wamv/sensors/cameras/front_left_camera_sensor/image_raw' in topics
            except: pass
        
        def get_targets():
            try:
                r = subprocess.run("source ~/vrx_ws/install/setup.bash && timeout 0.3 ros2 topic echo /gt/targets --once 2>/dev/null | head -30",
                                  shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=0.5)
                for m in re.finditer(r'"id":\s*"([^"]+)".*?"x":\s*([-\d.]+).*?"y":\s*([-\d.]+)', r.stdout, re.DOTALL):
                    self.targets[m.group(1)] = {'x': float(m.group(2)), 'y': float(m.group(3))}
            except: pass
        
        def get_tracks():
            try:
                r = subprocess.run("source ~/vrx_ws/install/setup.bash && timeout 0.3 ros2 topic echo /tracker/targets --once 2>/dev/null | head -40",
                                  shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=0.5)
                new_tracks = {}
                for m in re.finditer(r'"track_id":\s*"([^"]+)".*?"x":\s*([-\d.]+).*?"y":\s*([-\d.]+)', r.stdout, re.DOTALL):
                    new_tracks[m.group(1)] = {'x': float(m.group(2)), 'y': float(m.group(3))}
                self.tracks = new_tracks
            except: pass

        def get_mass_stats():
            now = time.time()
            if now - self.mass_last_fetch < 1.0:
                return
            self.mass_last_fetch = now
            try:
                # 融合不确定性
                r = subprocess.run("source ~/vrx_ws/install/setup.bash && timeout 0.5 ros2 topic echo /mass/fusion_uncertainty --once 2>/dev/null",
                                  shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=0.7)
                m = re.search(r'data:\s*([-\d.]+)', r.stdout)
                if m:
                    self.mass_stats['uncertainty'] = float(m.group(1))
            except:
                pass

            try:
                # 目标统计
                r = subprocess.run("source ~/vrx_ws/install/setup.bash && timeout 0.5 ros2 topic echo /mass/target_stats --once 2>/dev/null",
                                  shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=0.7)
                out = r.stdout
                m = re.search(r'Confirmed=(\d+)', out)
                if m:
                    self.mass_stats['confirmed'] = int(m.group(1))
                m = re.search(r'Candidates=(\d+)', out)
                if m:
                    self.mass_stats['candidates'] = int(m.group(1))
                m = re.search(r'Waves=(\d+)', out)
                if m:
                    self.mass_stats['waves'] = int(m.group(1))
            except:
                pass

            try:
                # 压缩统计
                r = subprocess.run("source ~/vrx_ws/install/setup.bash && timeout 0.5 ros2 topic echo /mass/compression_stats --once 2>/dev/null",
                                  shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=0.7)
                out = r.stdout
                m = re.search(r'Ratio=([\\d.]+)%', out)
                if m:
                    self.mass_stats['ratio'] = m.group(1) + "%"
                m = re.search(r'Bytes=(\\d+)', out)
                if m:
                    self.mass_stats['bytes'] = m.group(1)
            except:
                pass
        
        # 并行执行所有查询
        with concurrent.futures.ThreadPoolExecutor(max_workers=5) as ex:
            ex.submit(get_boat_pose)
            ex.submit(check_sensors)
            ex.submit(get_targets)
            ex.submit(get_tracks)
            ex.submit(get_mass_stats)
    
    def update_labels(self):
        self.pose_lbl['x'].config(text=f"{self.boat['x']:.1f}m")
        self.pose_lbl['y'].config(text=f"{self.boat['y']:.1f}m")
        self.pose_lbl['yaw'].config(text=f"{self.boat['yaw']:.0f}°")
        
        for k, lbl in self.sens_lbl.items():
            if self.sensors.get(k):
                lbl.config(text="✓", fg='#a6e3a1')
            else:
                lbl.config(text="--", fg='#6c7086')
        
        self.stat_lbl['tgt'].config(text=str(len(self.targets)))
        self.stat_lbl['trk'].config(text=str(len(self.tracks)))

        # 感知统计
        unc = self.mass_stats.get('uncertainty')
        self.mass_lbl['unc'].config(text=f"{unc:.3f}" if unc is not None else "--")
        self.mass_lbl['conf'].config(text=str(self.mass_stats.get('confirmed', 0)))
        self.mass_lbl['cand'].config(text=str(self.mass_stats.get('candidates', 0)))
        self.mass_lbl['wave'].config(text=str(self.mass_stats.get('waves', 0)))
        self.mass_lbl['ratio'].config(text=self.mass_stats.get('ratio') or "--")
        self.mass_lbl['bytes'].config(text=self.mass_stats.get('bytes') or "--")
        
        self.tgt_list.delete(0, tk.END)
        for tid, t in list(self.targets.items())[:8]:
            d = math.sqrt((t['x']-self.boat['x'])**2 + (t['y']-self.boat['y'])**2)
            self.tgt_list.insert(tk.END, f"{tid[:7]} D={d:.0f}m")
    
    def log_msg(self, msg):
        self.log.insert('end', f"[{datetime.now().strftime('%H:%M:%S')}] {msg}\n")
        self.log.see('end')
    
    def close(self):
        self.running = False
        try:
            self.stop_mass()
        except Exception:
            pass
        self.stop_all()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    VRXSimplePanel(root)
    root.mainloop()
