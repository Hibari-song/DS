#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Sensor Degradation Node - Iteration C
=====================================
模拟传感器在恶劣条件下的降级效果

功能:
1. 相机: 高斯噪声、运动模糊、雾效
2. LiDAR: 随机丢点、距离噪声、最大距离限制
3. 支持预设场景 (clear/foggy/rough_sea/night)

Smoke Test:
    cd ~/vrx_ws && source install/setup.bash
    python3 ~/vrx_ws/zihao_env/scripts/sensor_degradation.py --preset foggy
    
    # 验证
    ros2 topic hz /sensors/camera/degraded
    ros2 topic hz /sensors/lidar/degraded
"""

import os
import sys
import yaml
import random
import numpy as np
from typing import Optional, Dict, Any

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Header
import sensor_msgs_py.point_cloud2 as pc2


class SensorDegradationNode(Node):
    """传感器降级模拟节点"""
    
    def __init__(self, config_path: str, preset: Optional[str] = None):
        super().__init__('sensor_degradation')
        
        # 加载配置
        self.config = self._load_config(config_path)
        
        # 应用预设
        if preset and preset in self.config.get('presets', {}):
            self._apply_preset(preset)
            self.get_logger().info(f'Applied preset: {preset}')
        
        # 随机种子
        seed = self.config.get('global', {}).get('random_seed')
        if seed is not None:
            random.seed(seed)
            np.random.seed(seed)
        
        # 相机降级
        cam_cfg = self.config.get('camera', {})
        if cam_cfg.get('enabled', False):
            self.cam_sub = self.create_subscription(
                Image, 
                cam_cfg.get('input_topic', '/wamv/sensors/cameras/front_left_camera_sensor/image_raw'),
                self._camera_callback,
                10
            )
            self.cam_pub = self.create_publisher(
                Image,
                cam_cfg.get('output_topic', '/sensors/camera/degraded'),
                10
            )
            self.get_logger().info(f"Camera degradation enabled")
        
        # LiDAR降级
        lidar_cfg = self.config.get('lidar', {})
        if lidar_cfg.get('enabled', False):
            self.lidar_sub = self.create_subscription(
                PointCloud2,
                lidar_cfg.get('input_topic', '/wamv/sensors/lidars/lidar_wamv_sensor/scan/points'),
                self._lidar_callback,
                10
            )
            self.lidar_pub = self.create_publisher(
                PointCloud2,
                lidar_cfg.get('output_topic', '/sensors/lidar/degraded'),
                10
            )
            self.get_logger().info(f"LiDAR degradation enabled")
        
        self.get_logger().info('Sensor Degradation Node initialized')
    
    def _load_config(self, config_path: str) -> Dict[str, Any]:
        """加载配置文件"""
        if os.path.exists(config_path):
            with open(config_path, 'r') as f:
                return yaml.safe_load(f)
        else:
            self.get_logger().warn(f'Config not found: {config_path}, using defaults')
            return self._default_config()
    
    def _default_config(self) -> Dict[str, Any]:
        """默认配置"""
        return {
            'global': {'enabled': True},
            'camera': {
                'enabled': True,
                'input_topic': '/wamv/sensors/cameras/front_left_camera_sensor/image_raw',
                'output_topic': '/sensors/camera/degraded',
                'gaussian_noise': {'enabled': True, 'std': 15.0},
                'fog': {'enabled': True, 'density': 0.3}
            },
            'lidar': {
                'enabled': True,
                'input_topic': '/wamv/sensors/lidars/lidar_wamv_sensor/scan/points',
                'output_topic': '/sensors/lidar/degraded',
                'dropout': {'enabled': True, 'rate': 0.2},
                'range_noise': {'enabled': True, 'std': 0.05}
            }
        }
    
    def _apply_preset(self, preset_name: str):
        """应用预设配置"""
        preset = self.config.get('presets', {}).get(preset_name, {})
        for sensor, settings in preset.items():
            if sensor in self.config:
                for key, value in settings.items():
                    if key in self.config[sensor]:
                        if isinstance(value, dict):
                            self.config[sensor][key].update(value)
                        else:
                            self.config[sensor][key] = value
    
    def _camera_callback(self, msg: Image):
        """相机图像降级处理"""
        cam_cfg = self.config.get('camera', {})
        
        # 转换为numpy数组
        if msg.encoding == 'rgb8':
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, 3).copy()
        elif msg.encoding == 'bgr8':
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, 3).copy()
        elif msg.encoding == 'mono8':
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width).copy()
        else:
            # 尝试作为RGB处理
            try:
                img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                    msg.height, msg.width, 3).copy()
            except:
                self.get_logger().warn(f'Unsupported image encoding: {msg.encoding}')
                return
        
        # 高斯噪声
        noise_cfg = cam_cfg.get('gaussian_noise', {})
        if noise_cfg.get('enabled', False):
            std = noise_cfg.get('std', 15.0)
            noise = np.random.normal(0, std, img.shape)
            img = np.clip(img.astype(np.float32) + noise, 0, 255).astype(np.uint8)
        
        # 亮度调整
        bright_cfg = cam_cfg.get('brightness', {})
        if bright_cfg.get('enabled', False):
            low, high = bright_cfg.get('range', [-30, 30])
            delta = random.uniform(low, high)
            img = np.clip(img.astype(np.float32) + delta, 0, 255).astype(np.uint8)
        
        # 雾效
        fog_cfg = cam_cfg.get('fog', {})
        if fog_cfg.get('enabled', False):
            density = fog_cfg.get('density', 0.3)
            fog_color = np.array(fog_cfg.get('color', [200, 200, 200]), dtype=np.float32)
            if len(img.shape) == 3:
                img = (img.astype(np.float32) * (1 - density) + 
                       fog_color * density).astype(np.uint8)
        
        # 运动模糊 (简化版)
        blur_cfg = cam_cfg.get('motion_blur', {})
        if blur_cfg.get('enabled', False):
            kernel_size = blur_cfg.get('kernel_size', 5)
            if kernel_size > 1:
                # 简单的水平模糊
                kernel = np.ones((1, kernel_size), np.float32) / kernel_size
                if len(img.shape) == 3:
                    for i in range(3):
                        img[:, :, i] = np.convolve(
                            img[:, :, i].flatten(), 
                            kernel.flatten(), 
                            mode='same'
                        ).reshape(img.shape[:2])
        
        # 发布降级图像
        out_msg = Image()
        out_msg.header = msg.header
        out_msg.height = msg.height
        out_msg.width = msg.width
        out_msg.encoding = msg.encoding
        out_msg.is_bigendian = msg.is_bigendian
        out_msg.step = msg.step
        out_msg.data = img.tobytes()
        
        self.cam_pub.publish(out_msg)
    
    def _lidar_callback(self, msg: PointCloud2):
        """LiDAR点云降级处理"""
        lidar_cfg = self.config.get('lidar', {})
        
        try:
            # 读取点云
            points = list(pc2.read_points(msg, field_names=('x', 'y', 'z', 'intensity'), skip_nans=True))
            if not points:
                return
            
            points = np.array(points)
            
            # 随机丢点
            dropout_cfg = lidar_cfg.get('dropout', {})
            if dropout_cfg.get('enabled', False):
                rate = dropout_cfg.get('rate', 0.2)
                mask = np.random.random(len(points)) > rate
                points = points[mask]
            
            if len(points) == 0:
                return
            
            # 距离噪声
            range_cfg = lidar_cfg.get('range_noise', {})
            if range_cfg.get('enabled', False):
                std = range_cfg.get('std', 0.05)
                # 计算距离
                ranges = np.sqrt(points[:, 0]**2 + points[:, 1]**2 + points[:, 2]**2)
                # 添加噪声
                noise = np.random.normal(0, std, len(ranges))
                scale = (ranges + noise) / (ranges + 1e-6)
                points[:, 0] *= scale
                points[:, 1] *= scale
                points[:, 2] *= scale
            
            # 最大距离限制
            max_range_cfg = lidar_cfg.get('max_range', {})
            if max_range_cfg.get('enabled', False):
                max_dist = max_range_cfg.get('distance', 80.0)
                ranges = np.sqrt(points[:, 0]**2 + points[:, 1]**2 + points[:, 2]**2)
                mask = ranges < max_dist
                points = points[mask]
            
            if len(points) == 0:
                return
            
            # 强度噪声
            intensity_cfg = lidar_cfg.get('intensity_noise', {})
            if intensity_cfg.get('enabled', False) and points.shape[1] > 3:
                std = intensity_cfg.get('std', 10.0)
                points[:, 3] = np.clip(
                    points[:, 3] + np.random.normal(0, std, len(points)),
                    0, 255
                )
            
            # 创建输出点云
            fields = [
                PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
            ]
            
            out_msg = pc2.create_cloud(msg.header, fields, points)
            self.lidar_pub.publish(out_msg)
            
        except Exception as e:
            self.get_logger().warn(f'LiDAR processing error: {e}')


def main():
    import argparse
    parser = argparse.ArgumentParser(description='Sensor Degradation Node')
    parser.add_argument('--config', type=str, 
                        default=os.path.expanduser('~/vrx_ws/zihao_env/configs/sensor_degradation.yaml'),
                        help='Config file path')
    parser.add_argument('--preset', type=str, choices=['clear', 'foggy', 'rough_sea', 'night'],
                        help='Use preset configuration')
    args, _ = parser.parse_known_args()
    
    rclpy.init()
    node = SensorDegradationNode(args.config, args.preset)
    
    print(f"\n✅ Sensor Degradation running")
    print(f"   Preset: {args.preset or 'default'}")
    print(f"   Camera: /sensors/camera/degraded")
    print(f"   LiDAR: /sensors/lidar/degraded\n")
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
