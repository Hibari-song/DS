#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
目标跟踪节点 - Target Tracker
============================
基于卡尔曼滤波的多目标跟踪

功能:
1. 订阅 /gt/targets 获取观测数据
2. 卡尔曼滤波预测和更新
3. 多目标数据关联
4. 发布 /tracker/targets (跟踪结果)
5. 计算跟踪误差

启动方式:
    cd ~/vrx_ws && source install/setup.bash
    python3 ~/vrx_ws/zihao_env/scripts/target_tracker.py

验证:
    ros2 topic echo /tracker/targets --once
"""

import os
import sys
import json
import math
import time
import csv
import signal
import numpy as np
from datetime import datetime
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


@dataclass
class KalmanFilter:
    """2D 卡尔曼滤波器 (位置+速度)"""
    # 状态: [x, y, vx, vy]
    x: np.ndarray = field(default_factory=lambda: np.zeros(4))
    # 状态协方差
    P: np.ndarray = field(default_factory=lambda: np.eye(4) * 100)
    # 过程噪声
    Q: np.ndarray = field(default_factory=lambda: np.diag([1.0, 1.0, 0.5, 0.5]))
    # 观测噪声
    R: np.ndarray = field(default_factory=lambda: np.diag([2.0, 2.0]))
    
    # 跟踪ID
    track_id: str = ""
    target_type: str = "unknown"
    
    # 跟踪状态
    age: int = 0  # 帧数
    hits: int = 0  # 匹配次数
    misses: int = 0  # 丢失次数
    confirmed: bool = False
    
    # 历史
    history: List[Tuple[float, float]] = field(default_factory=list)
    
    def predict(self, dt: float):
        """预测步骤"""
        # 状态转移矩阵
        F = np.array([
            [1, 0, dt, 0],
            [0, 1, 0, dt],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])
        
        # 预测
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self.Q
        self.age += 1
    
    def update(self, z: np.ndarray):
        """更新步骤"""
        # 观测矩阵 (只观测位置)
        H = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0]
        ])
        
        # 卡尔曼增益
        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)
        
        # 更新
        y = z - H @ self.x  # 残差
        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ H) @ self.P
        
        # 更新统计
        self.hits += 1
        self.misses = 0
        
        # 确认跟踪
        if self.hits >= 3:
            self.confirmed = True
        
        # 记录历史
        self.history.append((self.x[0], self.x[1]))
        if len(self.history) > 100:
            self.history = self.history[-100:]
    
    def mark_missed(self):
        """标记丢失"""
        self.misses += 1
    
    def is_dead(self) -> bool:
        """检查是否应该删除"""
        return self.misses > 5 or (not self.confirmed and self.age > 10)
    
    @property
    def position(self) -> Tuple[float, float]:
        return (self.x[0], self.x[1])
    
    @property
    def velocity(self) -> Tuple[float, float]:
        return (self.x[2], self.x[3])
    
    @property
    def speed(self) -> float:
        return math.sqrt(self.x[2]**2 + self.x[3]**2)


class TargetTracker(Node):
    """多目标跟踪节点"""
    
    def __init__(self, output_dir: str = ""):
        super().__init__('target_tracker')
        
        self.output_dir = output_dir
        if output_dir:
            os.makedirs(output_dir, exist_ok=True)
        
        # 跟踪器字典
        self.trackers: Dict[str, KalmanFilter] = {}
        self.next_track_id = 0
        
        # 参数
        self.association_threshold = 20.0  # 数据关联距离阈值 (米)
        self.dt = 0.1  # 时间步长
        
        # 上次更新时间
        self.last_update_time = None
        
        # 跟踪历史 (用于评估)
        self.tracking_history: List[Dict] = []
        self.gt_history: List[Dict] = []
        
        # 订阅GT数据
        self.gt_sub = self.create_subscription(
            String, '/gt/targets',
            self._gt_callback,
            10
        )
        
        # 发布跟踪结果
        self.track_pub = self.create_publisher(
            String, '/tracker/targets', 10
        )
        
        # 发布跟踪误差
        self.error_pub = self.create_publisher(
            String, '/tracker/errors', 10
        )
        
        # 预测定时器 (10Hz)
        self.predict_timer = self.create_timer(0.1, self._predict_step)
        
        # 信号处理
        signal.signal(signal.SIGINT, self._shutdown_handler)
        signal.signal(signal.SIGTERM, self._shutdown_handler)
        
        self.get_logger().info('Target Tracker initialized')
        self.get_logger().info(f'  Association threshold: {self.association_threshold}m')
    
    def _gt_callback(self, msg: String):
        """处理GT数据 (作为观测输入)"""
        try:
            data = json.loads(msg.data)
            current_time = time.time()
            
            # 计算dt
            if self.last_update_time:
                self.dt = min(current_time - self.last_update_time, 0.5)
            self.last_update_time = current_time
            
            # 提取观测
            observations = []
            for target in data.get('targets', []):
                world = target.get('world', {})
                obs = {
                    'id': target.get('id', ''),
                    'type': target.get('type', 'unknown'),
                    'x': world.get('x', 0),
                    'y': world.get('y', 0),
                    'visible': target.get('visible', True)
                }
                observations.append(obs)
            
            # 调试输出
            if len(observations) > 0 and len(self.trackers) == 0:
                self.get_logger().info(f'Received {len(observations)} observations, creating trackers...')
                
                # 记录GT
                self.gt_history.append({
                    'timestamp': current_time,
                    'target_id': obs['id'],
                    'gt_x': obs['x'],
                    'gt_y': obs['y']
                })
            
            # 更新跟踪器
            self._update_trackers(observations)
            
            # 发布结果
            self._publish_tracks()
            
        except Exception as e:
            self.get_logger().warn(f'GT callback error: {e}')
    
    def _predict_step(self):
        """预测步骤"""
        for tracker in self.trackers.values():
            tracker.predict(self.dt)
    
    def _update_trackers(self, observations: List[Dict]):
        """更新跟踪器 (数据关联 + 卡尔曼更新)"""
        
        # 1. 计算距离矩阵
        track_ids = list(self.trackers.keys())
        obs_indices = list(range(len(observations)))
        
        if not track_ids or not observations:
            # 没有现有跟踪器，创建新的
            for obs in observations:
                self._create_tracker(obs)
            return
        
        # 距离矩阵
        dist_matrix = np.zeros((len(track_ids), len(observations)))
        for i, tid in enumerate(track_ids):
            tracker = self.trackers[tid]
            for j, obs in enumerate(observations):
                dx = tracker.x[0] - obs['x']
                dy = tracker.x[1] - obs['y']
                dist_matrix[i, j] = math.sqrt(dx*dx + dy*dy)
        
        # 2. 贪婪关联 (简化版匈牙利算法)
        matched_tracks = set()
        matched_obs = set()
        associations = []
        
        # 按距离排序
        indices = np.argsort(dist_matrix.flatten())
        for idx in indices:
            i, j = idx // len(observations), idx % len(observations)
            if i in matched_tracks or j in matched_obs:
                continue
            if dist_matrix[i, j] < self.association_threshold:
                associations.append((track_ids[i], j))
                matched_tracks.add(i)
                matched_obs.add(j)
        
        # 3. 更新匹配的跟踪器
        for tid, obs_idx in associations:
            obs = observations[obs_idx]
            z = np.array([obs['x'], obs['y']])
            self.trackers[tid].update(z)
            self.trackers[tid].target_type = obs['type']
        
        # 4. 标记未匹配的跟踪器
        for i, tid in enumerate(track_ids):
            if i not in matched_tracks:
                self.trackers[tid].mark_missed()
        
        # 5. 为未匹配的观测创建新跟踪器
        for j, obs in enumerate(observations):
            if j not in matched_obs:
                self._create_tracker(obs)
        
        # 6. 删除死亡的跟踪器
        dead_tracks = [tid for tid, t in self.trackers.items() if t.is_dead()]
        for tid in dead_tracks:
            del self.trackers[tid]
    
    def _create_tracker(self, obs: Dict):
        """创建新跟踪器"""
        track_id = f"track_{self.next_track_id:03d}"
        self.next_track_id += 1
        
        tracker = KalmanFilter()
        tracker.track_id = track_id
        tracker.target_type = obs.get('type', 'unknown')
        tracker.x = np.array([obs['x'], obs['y'], 0, 0])
        tracker.hits = 1
        tracker.confirmed = True  # 立即确认，简化测试
        
        self.trackers[track_id] = tracker
        self.get_logger().info(f'Created tracker: {track_id} at ({obs["x"]:.1f}, {obs["y"]:.1f})')
    
    def _publish_tracks(self):
        """发布跟踪结果"""
        current_time = time.time()
        
        tracks = []
        errors = []
        
        for tid, tracker in self.trackers.items():
            if not tracker.confirmed:
                continue
            
            track_data = {
                'track_id': tid,
                'target_type': tracker.target_type,
                'position': {'x': tracker.x[0], 'y': tracker.x[1]},
                'velocity': {'vx': tracker.x[2], 'vy': tracker.x[3]},
                'speed': tracker.speed,
                'age': tracker.age,
                'hits': tracker.hits,
                'confirmed': tracker.confirmed,
                'covariance': {
                    'pos_x': tracker.P[0, 0],
                    'pos_y': tracker.P[1, 1],
                    'vel_x': tracker.P[2, 2],
                    'vel_y': tracker.P[3, 3]
                }
            }
            tracks.append(track_data)
            
            # 记录历史
            self.tracking_history.append({
                'timestamp': current_time,
                'track_id': tid,
                'est_x': tracker.x[0],
                'est_y': tracker.x[1],
                'est_vx': tracker.x[2],
                'est_vy': tracker.x[3]
            })
        
        # 发布跟踪结果
        msg = String()
        msg.data = json.dumps({
            'timestamp': current_time,
            'num_tracks': len(tracks),
            'tracks': tracks
        }, indent=2)
        self.track_pub.publish(msg)
        
        # 计算并发布误差
        self._compute_and_publish_errors()
    
    def _compute_and_publish_errors(self):
        """计算跟踪误差"""
        if len(self.tracking_history) < 2 or len(self.gt_history) < 2:
            return
        
        # 简化: 计算最近的误差
        recent_tracks = self.tracking_history[-len(self.trackers):]
        recent_gt = self.gt_history[-len(self.trackers)*3:]
        
        errors = []
        for track in recent_tracks:
            # 找最近的GT
            min_dist = float('inf')
            best_gt = None
            for gt in recent_gt:
                dx = track['est_x'] - gt['gt_x']
                dy = track['est_y'] - gt['gt_y']
                dist = math.sqrt(dx*dx + dy*dy)
                if dist < min_dist:
                    min_dist = dist
                    best_gt = gt
            
            if best_gt and min_dist < 50:  # 50m以内认为是同一目标
                errors.append({
                    'track_id': track['track_id'],
                    'error_m': min_dist,
                    'gt_id': best_gt['target_id']
                })
        
        if errors:
            avg_error = sum(e['error_m'] for e in errors) / len(errors)
            max_error = max(e['error_m'] for e in errors)
            
            msg = String()
            msg.data = json.dumps({
                'timestamp': time.time(),
                'num_errors': len(errors),
                'avg_error_m': avg_error,
                'max_error_m': max_error,
                'errors': errors
            }, indent=2)
            self.error_pub.publish(msg)
    
    def _export_results(self):
        """导出跟踪结果"""
        if not self.output_dir:
            return
        
        # 导出跟踪历史
        track_csv = os.path.join(self.output_dir, 'tracking.csv')
        with open(track_csv, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['timestamp', 'track_id', 'est_x', 'est_y', 'est_vx', 'est_vy'])
            for record in self.tracking_history:
                writer.writerow([
                    record['timestamp'],
                    record['track_id'],
                    f"{record['est_x']:.3f}",
                    f"{record['est_y']:.3f}",
                    f"{record['est_vx']:.3f}",
                    f"{record['est_vy']:.3f}"
                ])
        
        self.get_logger().info(f'Exported tracking data to {track_csv}')
        
        # 导出统计
        stats = {
            'total_tracks': self.next_track_id,
            'active_tracks': len(self.trackers),
            'confirmed_tracks': sum(1 for t in self.trackers.values() if t.confirmed),
            'total_observations': len(self.gt_history),
            'tracking_records': len(self.tracking_history)
        }
        
        stats_json = os.path.join(self.output_dir, 'tracking_stats.json')
        with open(stats_json, 'w') as f:
            json.dump(stats, f, indent=2)
        
        self.get_logger().info(f'Exported stats to {stats_json}')
    
    def _shutdown_handler(self, signum, frame):
        """关闭处理"""
        self.get_logger().info('Shutting down tracker...')
        self._export_results()
        sys.exit(0)


def main():
    import argparse
    parser = argparse.ArgumentParser(description='Target Tracker')
    parser.add_argument('--output-dir', type=str, default='',
                        help='Output directory for tracking results')
    parser.add_argument('--threshold', type=float, default=20.0,
                        help='Association threshold in meters')
    args, _ = parser.parse_known_args()
    
    rclpy.init()
    tracker = TargetTracker(output_dir=args.output_dir)
    tracker.association_threshold = args.threshold
    
    print(f"\n✅ Target Tracker running")
    print(f"   Input:  /gt/targets")
    print(f"   Output: /tracker/targets, /tracker/errors")
    print(f"   Threshold: {args.threshold}m")
    print(f"   Press Ctrl+C to stop\n")
    
    try:
        rclpy.spin(tracker)
    except KeyboardInterrupt:
        pass
    finally:
        tracker._export_results()
        tracker.destroy_node()
        try:
            rclpy.shutdown()
        except:
            pass


if __name__ == '__main__':
    main()
