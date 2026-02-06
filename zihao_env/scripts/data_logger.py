#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Data Logger Node - Iteration D
==============================
记录传感器数据到rosbag2并导出统计CSV

功能:
1. 记录指定话题到rosbag2
2. 统计每个话题的消息数量和频率
3. 导出 sensors.csv 摘要

Smoke Test:
    cd ~/vrx_ws && source install/setup.bash
    python3 ~/vrx_ws/zihao_env/scripts/data_logger.py --output-dir /tmp/log_test --duration 10
    
    # 验证
    ls /tmp/log_test/
    cat /tmp/log_test/sensors.csv
"""

import os
import sys
import time
import csv
import json
import signal
import subprocess
import threading
from datetime import datetime
from typing import List, Dict, Optional
from collections import defaultdict

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image, PointCloud2, Imu, NavSatFix
from geometry_msgs.msg import PoseStamped


class DataLoggerNode(Node):
    """数据记录节点"""
    
    # 默认要记录的话题
    DEFAULT_TOPICS = [
        '/gt/targets',
        '/scenario/targets',
        '/sensors/camera/degraded',
        '/sensors/lidar/degraded',
        '/wamv/sensors/cameras/front_left_camera_sensor/image_raw',
        '/wamv/sensors/lidars/lidar_wamv_sensor/scan/points',
        '/wamv/sensors/imu/imu/data',
        '/wamv/sensors/gps/gps/fix',
    ]
    
    def __init__(self, output_dir: str, topics: Optional[List[str]] = None, 
                 duration: Optional[float] = None):
        super().__init__('data_logger')
        
        self.output_dir = output_dir
        self.topics = topics or self.DEFAULT_TOPICS
        self.duration = duration
        self.start_time = datetime.now()
        
        # 消息统计
        self.msg_counts: Dict[str, int] = defaultdict(int)
        self.msg_times: Dict[str, List[float]] = defaultdict(list)
        self.first_msg_time: Dict[str, float] = {}
        self.last_msg_time: Dict[str, float] = {}
        
        # rosbag进程
        self.bag_process = None
        self.bag_path = os.path.join(output_dir, 'sensor_bag')
        
        # 创建输出目录
        os.makedirs(output_dir, exist_ok=True)
        
        # 订阅话题进行统计
        self._setup_subscribers()
        
        # 启动rosbag2录制
        self._start_bag_recording()
        
        # 定时器用于显示状态
        self.status_timer = self.create_timer(5.0, self._print_status)
        
        # 持续时间定时器
        if duration:
            self.duration_timer = self.create_timer(duration, self._on_duration_end)
        
        # 信号处理
        signal.signal(signal.SIGINT, self._shutdown_handler)
        signal.signal(signal.SIGTERM, self._shutdown_handler)
        
        self.get_logger().info(f'Data Logger started, output: {output_dir}')
        self.get_logger().info(f'Recording {len(self.topics)} topics')
    
    def _setup_subscribers(self):
        """设置话题订阅器用于统计"""
        # 通用String话题
        for topic in ['/gt/targets', '/scenario/targets']:
            if topic in self.topics:
                self.create_subscription(
                    String, topic,
                    lambda msg, t=topic: self._msg_callback(t),
                    10
                )
        
        # 图像话题
        for topic in self.topics:
            if 'camera' in topic.lower() or 'image' in topic.lower():
                try:
                    self.create_subscription(
                        Image, topic,
                        lambda msg, t=topic: self._msg_callback(t),
                        10
                    )
                except:
                    pass
        
        # 点云话题
        for topic in self.topics:
            if 'lidar' in topic.lower() or 'points' in topic.lower():
                try:
                    self.create_subscription(
                        PointCloud2, topic,
                        lambda msg, t=topic: self._msg_callback(t),
                        10
                    )
                except:
                    pass
        
        # IMU话题
        for topic in self.topics:
            if 'imu' in topic.lower():
                try:
                    self.create_subscription(
                        Imu, topic,
                        lambda msg, t=topic: self._msg_callback(t),
                        10
                    )
                except:
                    pass
        
        # GPS话题
        for topic in self.topics:
            if 'gps' in topic.lower() or 'fix' in topic.lower():
                try:
                    self.create_subscription(
                        NavSatFix, topic,
                        lambda msg, t=topic: self._msg_callback(t),
                        10
                    )
                except:
                    pass
    
    def _msg_callback(self, topic: str):
        """消息回调用于统计"""
        now = time.time()
        self.msg_counts[topic] += 1
        self.msg_times[topic].append(now)
        
        if topic not in self.first_msg_time:
            self.first_msg_time[topic] = now
        self.last_msg_time[topic] = now
        
        # 只保留最近100条用于频率计算
        if len(self.msg_times[topic]) > 100:
            self.msg_times[topic] = self.msg_times[topic][-100:]
    
    def _start_bag_recording(self):
        """启动rosbag2录制"""
        # 构建录制命令
        topic_args = ' '.join([f'-t {t}' for t in self.topics])
        cmd = f'ros2 bag record -o {self.bag_path} {topic_args}'
        
        self.get_logger().info(f'Starting rosbag2: {cmd}')
        
        try:
            self.bag_process = subprocess.Popen(
                cmd.split(),
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE
            )
            self.get_logger().info('rosbag2 recording started')
        except Exception as e:
            self.get_logger().error(f'Failed to start rosbag2: {e}')
    
    def _stop_bag_recording(self):
        """停止rosbag2录制"""
        if self.bag_process:
            self.bag_process.terminate()
            try:
                self.bag_process.wait(timeout=5)
            except:
                self.bag_process.kill()
            self.get_logger().info('rosbag2 recording stopped')
    
    def _calc_frequency(self, topic: str) -> float:
        """计算话题频率"""
        times = self.msg_times.get(topic, [])
        if len(times) < 2:
            return 0.0
        return len(times) / (times[-1] - times[0] + 1e-6)
    
    def _print_status(self):
        """打印状态"""
        elapsed = (datetime.now() - self.start_time).total_seconds()
        total_msgs = sum(self.msg_counts.values())
        self.get_logger().info(
            f'Elapsed: {elapsed:.1f}s, Total messages: {total_msgs}'
        )
    
    def _on_duration_end(self):
        """持续时间结束"""
        self.get_logger().info('Duration reached, stopping...')
        self._export_and_shutdown()
    
    def _export_csv(self):
        """导出统计CSV"""
        csv_path = os.path.join(self.output_dir, 'sensors.csv')
        
        with open(csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                'topic', 'msg_count', 'frequency_hz', 
                'first_msg_time', 'last_msg_time', 'duration_sec'
            ])
            
            for topic in sorted(self.msg_counts.keys()):
                count = self.msg_counts[topic]
                freq = self._calc_frequency(topic)
                first = self.first_msg_time.get(topic, 0)
                last = self.last_msg_time.get(topic, 0)
                duration = last - first if first and last else 0
                
                writer.writerow([
                    topic, count, f'{freq:.2f}',
                    datetime.fromtimestamp(first).isoformat() if first else '',
                    datetime.fromtimestamp(last).isoformat() if last else '',
                    f'{duration:.2f}'
                ])
        
        self.get_logger().info(f'Exported statistics to {csv_path}')
        
        # 也导出JSON摘要
        summary = {
            'start_time': self.start_time.isoformat(),
            'end_time': datetime.now().isoformat(),
            'duration_sec': (datetime.now() - self.start_time).total_seconds(),
            'total_messages': sum(self.msg_counts.values()),
            'topics': {
                topic: {
                    'count': self.msg_counts[topic],
                    'frequency_hz': self._calc_frequency(topic)
                }
                for topic in self.msg_counts
            },
            'bag_path': self.bag_path
        }
        
        json_path = os.path.join(self.output_dir, 'recording_summary.json')
        with open(json_path, 'w') as f:
            json.dump(summary, f, indent=2)
        
        self.get_logger().info(f'Exported summary to {json_path}')
    
    def _export_and_shutdown(self):
        """导出并关闭"""
        self._stop_bag_recording()
        self._export_csv()
        rclpy.shutdown()
    
    def _shutdown_handler(self, signum, frame):
        """信号处理"""
        self.get_logger().info('Shutdown signal received')
        self._export_and_shutdown()
        sys.exit(0)


def main():
    import argparse
    parser = argparse.ArgumentParser(description='Data Logger Node')
    parser.add_argument('--output-dir', type=str, required=True,
                        help='Output directory for bag and CSV')
    parser.add_argument('--duration', type=float, default=None,
                        help='Recording duration in seconds')
    parser.add_argument('--topics', type=str, nargs='+', default=None,
                        help='Topics to record')
    args = parser.parse_args()
    
    rclpy.init()
    node = DataLoggerNode(
        output_dir=args.output_dir,
        topics=args.topics,
        duration=args.duration
    )
    
    print(f"\n✅ Data Logger running")
    print(f"   Output: {args.output_dir}")
    print(f"   Duration: {args.duration or 'unlimited'}s")
    print(f"   Press Ctrl+C to stop and export\n")
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_bag_recording()
        node._export_csv()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except:
            pass


if __name__ == '__main__':
    main()
