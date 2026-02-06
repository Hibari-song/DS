#!/usr/bin/env python3
"""
MASS感知系统监控面板 - 终端版
简单稳定，实时显示系统状态
"""

import subprocess
import time
import os
import sys
import signal
import threading
from datetime import datetime

class MASSMonitor:
    def __init__(self):
        self.running = True
        self.processes = {}
        signal.signal(signal.SIGINT, self.signal_handler)
        
    def signal_handler(self, sig, frame):
        self.running = False
        print("\n\n正在退出...")
        sys.exit(0)
    
    def clear_screen(self):
        os.system('clear')
    
    def run_cmd(self, cmd, timeout=2):
        try:
            result = subprocess.run(cmd, shell=True, capture_output=True, 
                                   text=True, timeout=timeout)
            return result.stdout.strip()
        except:
            return ""
    
    def get_wamv_position(self):
        """获取船舶位置"""
        try:
            output = self.run_cmd(
                "gz topic -e -t /world/sydney_regatta/dynamic_pose/info -n 1 2>/dev/null | "
                "grep -A 20 'name: \"wamv\"' | grep -E 'x:|y:|z:' | head -3"
            )
            lines = output.strip().split('\n')
            if len(lines) >= 2:
                x = float(lines[0].split(':')[1].strip())
                y = float(lines[1].split(':')[1].strip())
                return f"X: {x:.1f}m, Y: {y:.1f}m"
        except:
            pass
        return "未知"
    
    def get_sensor_status(self):
        """获取传感器状态"""
        sensors = {}
        topics = [
            ("/wamv/sensors/gps/gps/fix", "GPS"),
            ("/wamv/sensors/imu/imu/data", "IMU"),
            ("/wamv/sensors/lidars/lidar_wamv_sensor/points", "LiDAR"),
            ("/wamv/sensors/cameras/front_left_camera_sensor/image_raw", "Camera"),
        ]
        
        for topic, name in topics:
            hz = self.run_cmd(f"timeout 1 ros2 topic hz {topic} --window 3 2>&1 | grep 'average rate' | awk '{{print $3}}'")
            if hz:
                sensors[name] = f"{float(hz):.1f}Hz"
            else:
                sensors[name] = "---"
        
        return sensors
    
    def get_mass_topics(self):
        """获取MASS感知系统话题"""
        topics = self.run_cmd("ros2 topic list 2>/dev/null | grep mass")
        return topics.split('\n') if topics else []
    
    def get_node_status(self):
        """获取节点状态"""
        nodes = self.run_cmd("ros2 node list 2>/dev/null")
        mass_nodes = [n for n in nodes.split('\n') if 'mass' in n.lower() or 'sensor_fusion' in n.lower() or 'target' in n.lower()]
        return mass_nodes
    
    def start_perception_system(self):
        """启动感知系统"""
        print("\n🚀 正在启动MASS感知系统...")
        cmd = "cd ~/vrx_ws && source install/setup.bash && ros2 launch mass_perception mass_perception.launch.py"
        process = subprocess.Popen(cmd, shell=True, executable='/bin/bash',
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                  preexec_fn=os.setsid)
        self.processes['perception'] = process
        print("✓ 感知系统已启动")
        time.sleep(2)
    
    def stop_perception_system(self):
        """停止感知系统"""
        print("\n⏹ 正在停止感知系统...")
        self.run_cmd("pkill -f mass_perception")
        self.run_cmd("pkill -f sensor_fusion")
        self.run_cmd("pkill -f target_identification")
        self.run_cmd("pkill -f data_compression")
        for name, proc in self.processes.items():
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except:
                pass
        self.processes.clear()
        print("✓ 感知系统已停止")
    
    def display_status(self):
        """显示状态"""
        self.clear_screen()
        
        now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        
        print("╔════════════════════════════════════════════════════════════════╗")
        print("║      🚢 MASS 多源协同感知系统 - 监控面板                       ║")
        print("║      Maritime Autonomous Surface Ships Perception System       ║")
        print(f"╠════════════════════════════════════════════════════════════════╣")
        print(f"║  时间: {now}                                     ║")
        print("╠════════════════════════════════════════════════════════════════╣")
        
        # 船舶位置
        pos = self.get_wamv_position()
        print(f"║  📍 船舶位置: {pos:<48}║")
        print("╠════════════════════════════════════════════════════════════════╣")
        
        # 传感器状态
        print("║  📡 传感器状态:                                                ║")
        sensors = self.get_sensor_status()
        sensor_line = f"     GPS: {sensors.get('GPS', '---'):>8}  IMU: {sensors.get('IMU', '---'):>8}  LiDAR: {sensors.get('LiDAR', '---'):>8}  Camera: {sensors.get('Camera', '---'):>8}"
        print(f"║{sensor_line:<64}║")
        print("╠════════════════════════════════════════════════════════════════╣")
        
        # MASS节点状态
        print("║  🔧 MASS感知节点:                                              ║")
        nodes = self.get_node_status()
        if nodes:
            for node in nodes[:4]:
                print(f"║     🟢 {node:<54}║")
        else:
            print("║     ⚫ 无MASS节点运行                                         ║")
        print("╠════════════════════════════════════════════════════════════════╣")
        
        # MASS话题
        print("║  📊 MASS话题:                                                  ║")
        topics = self.get_mass_topics()
        if topics:
            for topic in topics[:5]:
                print(f"║     • {topic:<56}║")
        else:
            print("║     (无MASS话题)                                              ║")
        
        print("╠════════════════════════════════════════════════════════════════╣")
        print("║  操作: [1]启动感知 [2]停止感知 [3]刷新 [q]退出                 ║")
        print("╚════════════════════════════════════════════════════════════════╝")
    
    def run(self):
        """运行监控"""
        import select
        import sys
        import tty
        import termios
        
        old_settings = termios.tcgetattr(sys.stdin)
        try:
            tty.setcbreak(sys.stdin.fileno())
            
            while self.running:
                self.display_status()
                
                # 等待输入或超时刷新
                print("\n按键操作 (自动刷新中...): ", end='', flush=True)
                
                # 检查输入
                start_time = time.time()
                while time.time() - start_time < 5:  # 5秒刷新
                    if select.select([sys.stdin], [], [], 0.5)[0]:
                        key = sys.stdin.read(1)
                        if key == '1':
                            self.start_perception_system()
                            time.sleep(2)
                            break
                        elif key == '2':
                            self.stop_perception_system()
                            time.sleep(1)
                            break
                        elif key == '3':
                            break
                        elif key == 'q' or key == 'Q':
                            self.running = False
                            break
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        
        print("\n再见！")


def main():
    monitor = MASSMonitor()
    monitor.run()


if __name__ == "__main__":
    main()
