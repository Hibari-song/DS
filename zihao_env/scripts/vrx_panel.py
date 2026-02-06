#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX 交互式控制面板 - 简化稳定版
"""

import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext
import subprocess
import os
import time
import json
import re
from datetime import datetime
from pathlib import Path


class VRXPanel:
    def __init__(self, root):
        self.root = root
        self.root.title("🚢 VRX 控制面板")
        self.root.geometry("1200x800")
        self.root.configure(bg='#1a1a2e')
        
        # 路径
        self.scripts_path = Path(os.path.expanduser("~/vrx_ws/zihao_env/scripts"))
        
        # 状态
        self.running = True
        self.targets = {}
        self.tracks = {}
        
        # 视图
        self.view_scale = 1.0
        self.view_offset = [0, 0]
        self.drag_start = None
        
        # 参数
        self.num_targets = tk.IntVar(value=5)
        self.noise_level = tk.DoubleVar(value=0.1)
        
        # 模块状态
        self.modules_running = {'spawn': False, 'gt': False, 'tracker': False}
        
        self.create_ui()
        self.update_loop()
        
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
    
    def create_ui(self):
        # 顶部
        top = tk.Frame(self.root, bg='#1a1a2e')
        top.pack(fill='x', padx=10, pady=5)
        
        tk.Label(top, text="🚢 VRX 多传感器融合验证平台", 
                font=('Arial', 16, 'bold'), bg='#1a1a2e', fg='#00fff5').pack(side='left')
        
        self.status_lbl = tk.Label(top, text="● 就绪", font=('Arial', 10),
                                   bg='#1a1a2e', fg='#00ff00')
        self.status_lbl.pack(side='right')
        
        # 主区域
        main = tk.Frame(self.root, bg='#1a1a2e')
        main.pack(fill='both', expand=True, padx=10, pady=5)
        
        # 左侧控制
        left = tk.Frame(main, bg='#16213e', width=280)
        left.pack(side='left', fill='y', padx=5)
        left.pack_propagate(False)
        
        self.create_controls(left)
        
        # 中间可视化
        center = tk.Frame(main, bg='#0a1628')
        center.pack(side='left', fill='both', expand=True, padx=5)
        
        self.create_canvas(center)
        
        # 右侧状态
        right = tk.Frame(main, bg='#16213e', width=250)
        right.pack(side='right', fill='y', padx=5)
        right.pack_propagate(False)
        
        self.create_status(right)
    
    def create_controls(self, parent):
        # 模块控制
        tk.Label(parent, text="🎮 模块控制", font=('Arial', 12, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=10)
        
        # 目标生成
        f1 = tk.Frame(parent, bg='#16213e')
        f1.pack(fill='x', padx=10, pady=5)
        tk.Label(f1, text="🎯 目标生成", bg='#16213e', fg='white', width=12).pack(side='left')
        self.spawn_lbl = tk.Label(f1, text="停止", bg='#16213e', fg='#ff4444', width=6)
        self.spawn_lbl.pack(side='left')
        tk.Button(f1, text="▶", width=3, command=self.start_spawn).pack(side='right', padx=2)
        tk.Button(f1, text="■", width=3, command=self.stop_spawn).pack(side='right', padx=2)
        
        # 真值发布
        f2 = tk.Frame(parent, bg='#16213e')
        f2.pack(fill='x', padx=10, pady=5)
        tk.Label(f2, text="📡 真值发布", bg='#16213e', fg='white', width=12).pack(side='left')
        self.gt_lbl = tk.Label(f2, text="停止", bg='#16213e', fg='#ff4444', width=6)
        self.gt_lbl.pack(side='left')
        tk.Button(f2, text="▶", width=3, command=self.start_gt).pack(side='right', padx=2)
        tk.Button(f2, text="■", width=3, command=self.stop_gt).pack(side='right', padx=2)
        
        # 目标跟踪
        f3 = tk.Frame(parent, bg='#16213e')
        f3.pack(fill='x', padx=10, pady=5)
        tk.Label(f3, text="🔍 目标跟踪", bg='#16213e', fg='white', width=12).pack(side='left')
        self.tracker_lbl = tk.Label(f3, text="停止", bg='#16213e', fg='#ff4444', width=6)
        self.tracker_lbl.pack(side='left')
        tk.Button(f3, text="▶", width=3, command=self.start_tracker).pack(side='right', padx=2)
        tk.Button(f3, text="■", width=3, command=self.stop_tracker).pack(side='right', padx=2)
        
        # 快捷按钮
        tk.Button(parent, text="🚀 全部启动", bg='#00aa00', fg='white',
                 font=('Arial', 11, 'bold'), command=self.start_all).pack(fill='x', padx=10, pady=5)
        tk.Button(parent, text="⏹️ 全部停止", bg='#aa0000', fg='white',
                 font=('Arial', 11, 'bold'), command=self.stop_all).pack(fill='x', padx=10, pady=2)
        
        # 分隔
        tk.Frame(parent, bg='#00fff5', height=2).pack(fill='x', padx=10, pady=15)
        
        # 参数设置
        tk.Label(parent, text="⚙️ 环境参数", font=('Arial', 12, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=5)
        
        # 目标数量
        f4 = tk.Frame(parent, bg='#16213e')
        f4.pack(fill='x', padx=10, pady=5)
        tk.Label(f4, text="目标数量:", bg='#16213e', fg='white').pack(side='left')
        self.num_lbl = tk.Label(f4, text="5", bg='#16213e', fg='#00ff00', width=4)
        self.num_lbl.pack(side='right')
        tk.Scale(f4, from_=1, to=20, orient='horizontal', variable=self.num_targets,
                bg='#16213e', fg='white', highlightthickness=0,
                command=lambda v: self.num_lbl.config(text=str(int(float(v))))).pack(side='right', fill='x', expand=True)
        
        # 噪声等级
        f5 = tk.Frame(parent, bg='#16213e')
        f5.pack(fill='x', padx=10, pady=5)
        tk.Label(f5, text="噪声等级:", bg='#16213e', fg='white').pack(side='left')
        self.noise_lbl = tk.Label(f5, text="0.1", bg='#16213e', fg='#00ff00', width=4)
        self.noise_lbl.pack(side='right')
        tk.Scale(f5, from_=0, to=1, resolution=0.1, orient='horizontal', variable=self.noise_level,
                bg='#16213e', fg='white', highlightthickness=0,
                command=lambda v: self.noise_lbl.config(text=f"{float(v):.1f}")).pack(side='right', fill='x', expand=True)
        
        tk.Button(parent, text="🔄 应用并重启", bg='#0066aa', fg='white',
                 command=self.apply_restart).pack(fill='x', padx=10, pady=10)
        
        # 分隔
        tk.Frame(parent, bg='#00fff5', height=2).pack(fill='x', padx=10, pady=15)
        
        # 手动添加目标
        tk.Label(parent, text="➕ 手动添加目标", font=('Arial', 11, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=5)
        
        coord = tk.Frame(parent, bg='#16213e')
        coord.pack(fill='x', padx=10, pady=5)
        tk.Label(coord, text="X:", bg='#16213e', fg='white').pack(side='left')
        self.x_entry = tk.Entry(coord, width=6)
        self.x_entry.pack(side='left', padx=2)
        self.x_entry.insert(0, "100")
        tk.Label(coord, text="Y:", bg='#16213e', fg='white').pack(side='left', padx=(10,0))
        self.y_entry = tk.Entry(coord, width=6)
        self.y_entry.pack(side='left', padx=2)
        self.y_entry.insert(0, "100")
        
        tk.Button(parent, text="添加目标", command=self.add_target).pack(fill='x', padx=10, pady=5)
        
        tk.Label(parent, text="💡 提示: 双击画布也可添加目标", 
                bg='#16213e', fg='#888888', font=('Arial', 9)).pack(pady=5)
    
    def create_canvas(self, parent):
        tk.Label(parent, text="📍 实时可视化 (滚轮缩放, 拖动平移, 双击添加目标)", 
                bg='#0a1628', fg='#00fff5', font=('Arial', 10)).pack(pady=5)
        
        self.canvas = tk.Canvas(parent, bg='#0a1628', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)
        
        # 绑定事件
        self.canvas.bind('<Button-4>', lambda e: self.zoom(1.1))
        self.canvas.bind('<Button-5>', lambda e: self.zoom(0.9))
        self.canvas.bind('<MouseWheel>', lambda e: self.zoom(1.1 if e.delta > 0 else 0.9))
        self.canvas.bind('<ButtonPress-1>', self.drag_start_handler)
        self.canvas.bind('<B1-Motion>', self.drag_handler)
        self.canvas.bind('<Double-Button-1>', self.double_click_add)
        
        # 工具栏
        toolbar = tk.Frame(parent, bg='#0a1628')
        toolbar.pack(fill='x', pady=5)
        tk.Button(toolbar, text="🔍+", command=lambda: self.zoom(1.2)).pack(side='left', padx=2)
        tk.Button(toolbar, text="🔍-", command=lambda: self.zoom(0.8)).pack(side='left', padx=2)
        tk.Button(toolbar, text="🏠 重置", command=self.reset_view).pack(side='left', padx=5)
        tk.Button(toolbar, text="🗑️ 清空", command=self.clear_targets).pack(side='left', padx=2)
    
    def create_status(self, parent):
        # 统计
        tk.Label(parent, text="📊 实时统计", font=('Arial', 12, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=10)
        
        stats = tk.Frame(parent, bg='#16213e')
        stats.pack(fill='x', padx=10)
        
        self.stat_labels = {}
        for key, name in [('targets', '🎯 目标'), ('tracks', '📍 跟踪'), ('fps', '⏱️ 刷新')]:
            row = tk.Frame(stats, bg='#16213e')
            row.pack(fill='x', pady=3)
            tk.Label(row, text=name, bg='#16213e', fg='white').pack(side='left')
            self.stat_labels[key] = tk.Label(row, text="0", bg='#16213e', fg='#00ff00')
            self.stat_labels[key].pack(side='right')
        
        # 目标列表
        tk.Label(parent, text="📋 目标列表", font=('Arial', 12, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=10)
        
        list_frame = tk.Frame(parent, bg='#16213e')
        list_frame.pack(fill='both', expand=True, padx=10)
        
        self.target_list = tk.Listbox(list_frame, bg='#0a1628', fg='#00ff00',
                                      font=('Consolas', 9), selectmode='single')
        self.target_list.pack(fill='both', expand=True)
        
        tk.Button(parent, text="删除选中", command=self.delete_selected).pack(fill='x', padx=10, pady=5)
        
        # 日志
        tk.Label(parent, text="📜 日志", font=('Arial', 12, 'bold'),
                bg='#16213e', fg='#00fff5').pack(pady=10)
        
        self.log = scrolledtext.ScrolledText(parent, height=8, bg='#0a1628', fg='#00ff00',
                                             font=('Consolas', 8))
        self.log.pack(fill='x', padx=10, pady=5)
    
    # ===== 模块控制 =====
    
    def run_cmd(self, cmd):
        return subprocess.Popen(
            f"source ~/vrx_ws/install/setup.bash && {cmd}",
            shell=True, executable='/bin/bash',
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
    
    def start_spawn(self):
        num = self.num_targets.get()
        self.run_cmd(f"python3 {self.scripts_path}/spawn_targets.py --num {num} --seed {int(time.time())}")
        self.modules_running['spawn'] = True
        self.spawn_lbl.config(text="运行", fg='#00ff00')
        self.add_log(f"启动目标生成: {num}个")
    
    def stop_spawn(self):
        subprocess.run("pkill -f spawn_targets", shell=True, stderr=subprocess.DEVNULL)
        self.modules_running['spawn'] = False
        self.spawn_lbl.config(text="停止", fg='#ff4444')
        self.add_log("停止目标生成")
    
    def start_gt(self):
        self.run_cmd(f"python3 {self.scripts_path}/gt_publisher.py")
        self.modules_running['gt'] = True
        self.gt_lbl.config(text="运行", fg='#00ff00')
        self.add_log("启动真值发布")
    
    def stop_gt(self):
        subprocess.run("pkill -f gt_publisher", shell=True, stderr=subprocess.DEVNULL)
        self.modules_running['gt'] = False
        self.gt_lbl.config(text="停止", fg='#ff4444')
        self.add_log("停止真值发布")
    
    def start_tracker(self):
        self.run_cmd(f"python3 {self.scripts_path}/target_tracker.py")
        self.modules_running['tracker'] = True
        self.tracker_lbl.config(text="运行", fg='#00ff00')
        self.add_log("启动目标跟踪")
    
    def stop_tracker(self):
        subprocess.run("pkill -f target_tracker", shell=True, stderr=subprocess.DEVNULL)
        self.modules_running['tracker'] = False
        self.tracker_lbl.config(text="停止", fg='#ff4444')
        self.add_log("停止目标跟踪")
    
    def start_all(self):
        self.add_log("🚀 启动所有模块...")
        self.start_spawn()
        self.root.after(2000, self.start_gt)
        self.root.after(4000, self.start_tracker)
        self.root.after(5000, lambda: self.add_log("✅ 全部启动完成"))
    
    def stop_all(self):
        self.add_log("⏹️ 停止所有模块...")
        self.stop_tracker()
        self.stop_gt()
        self.stop_spawn()
        self.add_log("✅ 全部停止")
    
    def apply_restart(self):
        self.add_log("🔄 应用参数并重启...")
        self.stop_all()
        self.root.after(2000, self.start_all)
    
    # ===== 目标管理 =====
    
    def add_target(self):
        try:
            x = float(self.x_entry.get())
            y = float(self.y_entry.get())
            tid = f"manual_{int(time.time())}"
            self.targets[tid] = {'x': x, 'y': y, 'type': 'manual'}
            self.add_log(f"添加目标 ({x:.0f}, {y:.0f})")
            self.update_target_list()
        except ValueError:
            messagebox.showerror("错误", "请输入有效坐标")
    
    def double_click_add(self, event):
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        cx, cy = w/2, h/2
        x = (event.x - cx - self.view_offset[0]) / (self.view_scale * 0.5)
        y = -(event.y - cy - self.view_offset[1]) / (self.view_scale * 0.5)
        
        tid = f"click_{int(time.time())}"
        self.targets[tid] = {'x': x, 'y': y, 'type': 'manual'}
        self.add_log(f"添加目标 ({x:.0f}, {y:.0f})")
        self.update_target_list()
    
    def delete_selected(self):
        sel = self.target_list.curselection()
        if sel:
            item = self.target_list.get(sel[0])
            tid = item.split()[0]
            if tid in self.targets:
                del self.targets[tid]
                self.add_log(f"删除目标 {tid}")
                self.update_target_list()
    
    def clear_targets(self):
        self.targets.clear()
        self.tracks.clear()
        self.add_log("清空所有目标")
        self.update_target_list()
    
    def update_target_list(self):
        self.target_list.delete(0, tk.END)
        for tid, t in self.targets.items():
            self.target_list.insert(tk.END, f"{tid[:12]} ({t['x']:.0f}, {t['y']:.0f})")
    
    # ===== 可视化 =====
    
    def draw(self):
        self.canvas.delete('all')
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w < 10: return
        
        cx, cy = w/2 + self.view_offset[0], h/2 + self.view_offset[1]
        
        # 网格
        grid = 100 * self.view_scale * 0.5
        for i in range(-10, 11):
            x = cx + i * grid
            y = cy + i * grid
            self.canvas.create_line(x, 0, x, h, fill='#1a2a3a')
            self.canvas.create_line(0, y, w, y, fill='#1a2a3a')
        
        # 坐标轴
        self.canvas.create_line(0, cy, w, cy, fill='#2a4a6a', width=2)
        self.canvas.create_line(cx, 0, cx, h, fill='#2a4a6a', width=2)
        
        # 船
        self.canvas.create_polygon(cx, cy-15, cx-10, cy+10, cx+10, cy+10,
                                  fill='#00ff00', outline='white', width=2)
        self.canvas.create_text(cx, cy+25, text="WAM-V", fill='#00ff00', font=('Arial', 9))
        
        # 真值目标
        for tid, t in self.targets.items():
            px = cx + t['x'] * self.view_scale * 0.5
            py = cy - t['y'] * self.view_scale * 0.5
            color = '#ff8800' if t.get('type') == 'manual' else '#ffff00'
            self.canvas.create_oval(px-8, py-8, px+8, py+8, fill=color, outline='white')
            self.canvas.create_text(px, py-15, text=tid[:8], fill='white', font=('Arial', 7))
        
        # 跟踪目标
        for tid, t in self.tracks.items():
            px = cx + t['x'] * self.view_scale * 0.5
            py = cy - t['y'] * self.view_scale * 0.5
            self.canvas.create_oval(px-10, py-10, px+10, py+10, outline='#00aaff', width=2)
            self.canvas.create_text(px, py-18, text=tid[:8], fill='#00aaff', font=('Arial', 7))
    
    def zoom(self, factor):
        self.view_scale = max(0.2, min(5.0, self.view_scale * factor))
    
    def drag_start_handler(self, event):
        self.drag_start = (event.x, event.y)
    
    def drag_handler(self, event):
        if self.drag_start:
            dx, dy = event.x - self.drag_start[0], event.y - self.drag_start[1]
            self.view_offset[0] += dx
            self.view_offset[1] += dy
            self.drag_start = (event.x, event.y)
    
    def reset_view(self):
        self.view_scale = 1.0
        self.view_offset = [0, 0]
    
    # ===== 数据更新 =====
    
    def fetch_data(self):
        try:
            # 获取GT数据
            result = subprocess.run(
                "source ~/vrx_ws/install/setup.bash && ros2 topic echo /gt/targets --once 2>/dev/null | head -20",
                shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=1
            )
            if 'data:' in result.stdout:
                match = re.search(r'"targets":\s*\[(.*?)\]', result.stdout, re.DOTALL)
                if match:
                    # 简单解析
                    for m in re.finditer(r'"id":\s*"([^"]+)".*?"x":\s*([-\d.]+).*?"y":\s*([-\d.]+)', match.group(1), re.DOTALL):
                        tid, x, y = m.groups()
                        if tid not in self.targets or not self.targets[tid].get('type') == 'manual':
                            self.targets[tid] = {'x': float(x), 'y': float(y), 'type': 'auto'}
            
            # 获取跟踪数据
            result = subprocess.run(
                "source ~/vrx_ws/install/setup.bash && ros2 topic echo /tracker/targets --once 2>/dev/null | head -30",
                shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=1
            )
            if 'data:' in result.stdout:
                self.tracks.clear()
                for m in re.finditer(r'"track_id":\s*"([^"]+)".*?"x":\s*([-\d.]+).*?"y":\s*([-\d.]+)', result.stdout, re.DOTALL):
                    tid, x, y = m.groups()
                    self.tracks[tid] = {'x': float(x), 'y': float(y)}
        except:
            pass
    
    def update_loop(self):
        if not self.running:
            return
        
        self.fetch_data()
        self.draw()
        
        # 更新统计
        self.stat_labels['targets'].config(text=str(len(self.targets)))
        self.stat_labels['tracks'].config(text=str(len(self.tracks)))
        self.stat_labels['fps'].config(text="5 Hz")
        
        self.root.after(200, self.update_loop)
    
    def add_log(self, msg):
        ts = datetime.now().strftime("%H:%M:%S")
        self.log.insert('end', f"[{ts}] {msg}\n")
        self.log.see('end')
    
    def on_close(self):
        self.running = False
        self.stop_all()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = VRXPanel(root)
    root.mainloop()
