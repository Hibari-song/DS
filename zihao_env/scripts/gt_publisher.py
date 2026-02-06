#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX Ground Truth Publisher Node
===============================
发布目标的真值位置 (世界坐标系 + 船体坐标系)

功能:
1. 订阅 /scenario/targets 获取目标列表
2. 从 Gazebo 获取目标和 WAM-V 的实时位姿
3. 计算目标在船体坐标系中的位置
4. 发布 /gt/targets (10Hz)
5. 导出 gt.csv

Smoke Test:
    # Terminal 1: 确保仿真运行
    # Terminal 2: 运行 GT 发布器
    cd ~/vrx_ws && source install/setup.bash
    python3 ~/vrx_ws/zihao_env/scripts/gt_publisher.py --output-dir /tmp/gt_test
    
    # Terminal 3: 验证
    ros2 topic echo /gt/targets --once
"""

import os
import sys
import json
import math
import time
import csv
import argparse
import subprocess
from dataclasses import dataclass, field
from typing import List, Dict, Optional, Tuple
from threading import Lock

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, Point, Quaternion
import numpy as np


@dataclass
class TargetGT:
    """目标真值数据"""
    id: str
    type: str
    # 世界坐标系
    world_x: float = 0.0
    world_y: float = 0.0
    world_z: float = 0.0
    # 船体坐标系
    body_x: float = 0.0
    body_y: float = 0.0
    body_z: float = 0.0
    # 距离和方位
    range: float = 0.0
    bearing: float = 0.0  # rad
    # 可见性
    visible: bool = True
    last_update: float = 0.0


class GroundTruthPublisher(Node):
    """Ground Truth 发布器"""
    
    def __init__(self, output_dir: Optional[str] = None):
        super().__init__('gt_publisher')
        
        self.output_dir = output_dir
        self.targets: Dict[str, TargetGT] = {}
        self.wamv_pose = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}
        self.world_name = 'perception_planning_world'
        self.data_lock = Lock()
        
        # GT 历史记录 (用于导出 CSV)
        self.gt_history: List[dict] = []
        self.start_time = time.time()
        
        # 发布者
        self.gt_pub = self.create_publisher(String, '/gt/targets', 10)
        
        # 订阅目标列表
        self.targets_sub = self.create_subscription(
            String, '/scenario/targets', self._targets_callback, 10)
        
        # 定时器: 10Hz 更新和发布
        self.update_timer = self.create_timer(0.1, self._update_and_publish)
        
        # 获取世界名称
        self._detect_world_name()
        
        self.get_logger().info(f'GT Publisher initialized. World: {self.world_name}')
    
    def _detect_world_name(self):
        """检测 Gazebo 世界名称"""
        try:
            result = subprocess.run(
                ['gz', 'topic', '-l'],
                capture_output=True, text=True, timeout=5
            )
            for line in result.stdout.split('\n'):
                if '/world/' in line and '/pose' in line:
                    parts = line.split('/')
                    for i, p in enumerate(parts):
                        if p == 'world' and i + 1 < len(parts):
                            self.world_name = parts[i + 1]
                            return
        except Exception as e:
            self.get_logger().warn(f'Could not detect world name: {e}')
    
    def _targets_callback(self, msg: String):
        """处理目标列表"""
        try:
            data = json.loads(msg.data)
            with self.data_lock:
                for t in data.get('targets', []):
                    tid = t['id']
                    if tid not in self.targets:
                        self.targets[tid] = TargetGT(
                            id=tid,
                            type=t.get('type', 'unknown')
                        )
                    # 更新初始位置 (从 spawn 配置)
                    pos = t.get('position', {})
                    self.targets[tid].world_x = pos.get('x', 0.0)
                    self.targets[tid].world_y = pos.get('y', 0.0)
                    self.targets[tid].world_z = pos.get('z', 0.0)
        except Exception as e:
            self.get_logger().warn(f'Failed to parse targets: {e}')
    
    def _get_pose_from_gazebo(self, model_name: str) -> Optional[Tuple[float, float, float, float]]:
        """从 Gazebo 获取模型位姿 (x, y, z, yaw)"""
        try:
            # 使用 gz model 命令获取位姿
            cmd = ['gz', 'model', '-m', model_name, '-p']
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=2)
            
            if result.returncode == 0 and result.stdout:
                # 解析输出: "x y z roll pitch yaw"
                parts = result.stdout.strip().split()
                if len(parts) >= 6:
                    x = float(parts[0])
                    y = float(parts[1])
                    z = float(parts[2])
                    yaw = float(parts[5])
                    return (x, y, z, yaw)
        except Exception as e:
            pass
        return None
    
    def _update_wamv_pose(self):
        """更新 WAM-V 位姿"""
        pose = self._get_pose_from_gazebo('wamv')
        if pose:
            self.wamv_pose['x'] = pose[0]
            self.wamv_pose['y'] = pose[1]
            self.wamv_pose['z'] = pose[2]
            self.wamv_pose['yaw'] = pose[3]
    
    def _world_to_body(self, world_x: float, world_y: float, world_z: float) -> Tuple[float, float, float]:
        """世界坐标系转船体坐标系"""
        # 相对于船的位置
        dx = world_x - self.wamv_pose['x']
        dy = world_y - self.wamv_pose['y']
        dz = world_z - self.wamv_pose['z']
        
        # 旋转到船体坐标系
        yaw = self.wamv_pose['yaw']
        cos_yaw = math.cos(-yaw)
        sin_yaw = math.sin(-yaw)
        
        body_x = dx * cos_yaw - dy * sin_yaw
        body_y = dx * sin_yaw + dy * cos_yaw
        body_z = dz
        
        return (body_x, body_y, body_z)
    
    def _update_and_publish(self):
        """更新位姿并发布 GT"""
        current_time = time.time()
        
        # 更新 WAM-V 位姿
        self._update_wamv_pose()
        
        with self.data_lock:
            # 更新每个目标
            for tid, target in self.targets.items():
                # 尝试从 Gazebo 获取最新位姿
                pose = self._get_pose_from_gazebo(tid)
                if pose:
                    target.world_x = pose[0]
                    target.world_y = pose[1]
                    target.world_z = pose[2]
                    target.visible = True
                    target.last_update = current_time
                else:
                    # 如果获取失败，检查是否超时
                    if current_time - target.last_update > 5.0:
                        target.visible = False
                
                # 计算船体坐标系位置
                body_x, body_y, body_z = self._world_to_body(
                    target.world_x, target.world_y, target.world_z)
                target.body_x = body_x
                target.body_y = body_y
                target.body_z = body_z
                
                # 计算距离和方位
                target.range = math.sqrt(body_x**2 + body_y**2)
                target.bearing = math.atan2(body_y, body_x)
            
            # 构建消息
            gt_data = {
                'timestamp': current_time,
                'sim_time': current_time - self.start_time,
                'wamv': {
                    'x': self.wamv_pose['x'],
                    'y': self.wamv_pose['y'],
                    'z': self.wamv_pose['z'],
                    'yaw': self.wamv_pose['yaw']
                },
                'targets': [
                    {
                        'id': t.id,
                        'type': t.type,
                        'world': {'x': t.world_x, 'y': t.world_y, 'z': t.world_z},
                        'body': {'x': t.body_x, 'y': t.body_y, 'z': t.body_z},
                        'range': t.range,
                        'bearing': t.bearing,
                        'bearing_deg': math.degrees(t.bearing),
                        'visible': t.visible
                    }
                    for t in self.targets.values()
                ]
            }
            
            # 发布
            msg = String()
            msg.data = json.dumps(gt_data)
            self.gt_pub.publish(msg)
            
            # 记录历史
            self.gt_history.append(gt_data)
    
    def export_csv(self, filepath: str = None):
        """导出 GT 到 CSV"""
        if filepath is None:
            if self.output_dir:
                os.makedirs(self.output_dir, exist_ok=True)
                filepath = os.path.join(self.output_dir, 'gt.csv')
            else:
                filepath = '/tmp/gt.csv'
        
        with self.data_lock:
            if not self.gt_history:
                self.get_logger().warn('No GT data to export')
                return None
            
            # 展开数据
            rows = []
            for record in self.gt_history:
                timestamp = record['timestamp']
                sim_time = record['sim_time']
                wamv = record['wamv']
                
                for target in record['targets']:
                    rows.append({
                        'timestamp': timestamp,
                        'sim_time': sim_time,
                        'wamv_x': wamv['x'],
                        'wamv_y': wamv['y'],
                        'wamv_z': wamv['z'],
                        'wamv_yaw': wamv['yaw'],
                        'target_id': target['id'],
                        'target_type': target['type'],
                        'world_x': target['world']['x'],
                        'world_y': target['world']['y'],
                        'world_z': target['world']['z'],
                        'body_x': target['body']['x'],
                        'body_y': target['body']['y'],
                        'body_z': target['body']['z'],
                        'range': target['range'],
                        'bearing_rad': target['bearing'],
                        'bearing_deg': target['bearing_deg'],
                        'visible': target['visible']
                    })
            
            # 写入 CSV
            if rows:
                fieldnames = list(rows[0].keys())
                with open(filepath, 'w', newline='') as f:
                    writer = csv.DictWriter(f, fieldnames=fieldnames)
                    writer.writeheader()
                    writer.writerows(rows)
                
                self.get_logger().info(f'Exported {len(rows)} GT records to: {filepath}')
                return filepath
        
        return None


def main():
    parser = argparse.ArgumentParser(description='VRX Ground Truth Publisher')
    parser.add_argument('--output-dir', type=str, default=None, help='Output directory for CSV')
    parser.add_argument('--duration', type=int, default=0, help='Run duration (0=infinite)')
    
    args = parser.parse_args()
    
    rclpy.init()
    
    gt_pub = GroundTruthPublisher(output_dir=args.output_dir)
    
    try:
        print('\n✅ GT Publisher running at 10Hz')
        print('   Verify: ros2 topic echo /gt/targets --once')
        print('   Press Ctrl+C to stop and export CSV\n')
        
        if args.duration > 0:
            # 运行指定时长
            start = time.time()
            while rclpy.ok() and (time.time() - start) < args.duration:
                rclpy.spin_once(gt_pub, timeout_sec=0.1)
        else:
            rclpy.spin(gt_pub)
            
    except KeyboardInterrupt:
        pass
    finally:
        # 导出 CSV
        gt_pub.export_csv()
        gt_pub.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
