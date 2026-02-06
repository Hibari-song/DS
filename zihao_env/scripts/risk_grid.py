#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Risk Grid Publisher - Iteration E
=================================
基于目标位置计算风险网格和不确定性

功能:
1. 订阅 /gt/targets 获取目标位置
2. 计算风险网格 (基于距离)
3. 发布 /risk/grid (nav_msgs/OccupancyGrid)
4. 发布 /uncertainty/targets (每个目标的不确定性)
5. 导出 risk.csv

Smoke Test:
    cd ~/vrx_ws && source install/setup.bash
    python3 ~/vrx_ws/zihao_env/scripts/risk_grid.py --output-dir /tmp/risk_test
    
    # 验证
    ros2 topic echo /risk/grid --once
    ros2 topic echo /uncertainty/targets --once
"""

import os
import sys
import json
import math
import csv
import signal
import time
from datetime import datetime
from typing import List, Dict, Optional, Tuple
from dataclasses import dataclass
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Header
from nav_msgs.msg import OccupancyGrid, MapMetaData
from geometry_msgs.msg import Pose, Point, Quaternion


@dataclass
class TargetRisk:
    """目标风险数据"""
    target_id: str
    target_type: str
    world_x: float
    world_y: float
    distance: float
    bearing_deg: float
    risk_level: float  # 0-1
    uncertainty: float  # 0-1
    visible: bool


class RiskGridPublisher(Node):
    """风险网格发布节点"""
    
    def __init__(self, output_dir: str):
        super().__init__('risk_grid_publisher')
        
        self.output_dir = output_dir
        os.makedirs(output_dir, exist_ok=True)
        
        # 风险网格参数
        self.grid_resolution = 2.0  # 米/格
        self.grid_width = 200  # 格子数
        self.grid_height = 200
        self.grid_origin_x = -200.0  # 世界坐标
        self.grid_origin_y = -200.0
        
        # 风险参数
        self.risk_radius = 30.0  # 风险影响半径 (米)
        self.collision_radius = 5.0  # 碰撞半径 (米)
        
        # 不确定性模型参数
        self.base_uncertainty = 0.1
        self.distance_uncertainty_factor = 0.005  # 每米增加的不确定性
        self.visibility_uncertainty_boost = 0.3  # 不可见时增加的不确定性
        
        # 数据
        self.current_targets: List[TargetRisk] = []
        self.risk_history: List[Dict] = []
        self.boat_pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        
        # 订阅GT话题
        self.gt_sub = self.create_subscription(
            String, '/gt/targets',
            self._gt_callback,
            10
        )
        
        # 发布者
        self.risk_grid_pub = self.create_publisher(
            OccupancyGrid, '/risk/grid', 10
        )
        self.uncertainty_pub = self.create_publisher(
            String, '/uncertainty/targets', 10
        )
        
        # 发布定时器 (5Hz)
        self.publish_timer = self.create_timer(0.2, self._publish_risk)
        
        # 信号处理
        signal.signal(signal.SIGINT, self._shutdown_handler)
        signal.signal(signal.SIGTERM, self._shutdown_handler)
        
        self.get_logger().info('Risk Grid Publisher initialized')
    
    def _gt_callback(self, msg: String):
        """处理GT数据"""
        try:
            data = json.loads(msg.data)
            
            # 更新船体位置
            if 'wamv' in data and data['wamv']:
                self.boat_pose = {
                    'x': data['wamv'].get('x', 0.0),
                    'y': data['wamv'].get('y', 0.0),
                    'yaw': data['wamv'].get('yaw', 0.0)
                }
            
            # 更新目标列表
            self.current_targets = []
            for target in data.get('targets', []):
                world = target.get('world', {})
                body = target.get('body', {})
                
                target_risk = TargetRisk(
                    target_id=target.get('id', ''),
                    target_type=target.get('type', 'unknown'),
                    world_x=world.get('x', 0.0),
                    world_y=world.get('y', 0.0),
                    distance=body.get('range', 0.0),
                    bearing_deg=body.get('bearing_deg', 0.0),
                    risk_level=0.0,
                    uncertainty=0.0,
                    visible=target.get('visible', False)
                )
                
                # 计算风险和不确定性
                target_risk.risk_level = self._calc_risk(target_risk)
                target_risk.uncertainty = self._calc_uncertainty(target_risk)
                
                self.current_targets.append(target_risk)
                
        except Exception as e:
            self.get_logger().warn(f'Failed to parse GT: {e}')
    
    def _calc_risk(self, target: TargetRisk) -> float:
        """计算目标风险等级 (0-1)"""
        if target.distance < self.collision_radius:
            return 1.0
        elif target.distance > self.risk_radius:
            return 0.0
        else:
            # 线性衰减
            return 1.0 - (target.distance - self.collision_radius) / (self.risk_radius - self.collision_radius)
    
    def _calc_uncertainty(self, target: TargetRisk) -> float:
        """计算目标不确定性 (0-1)"""
        uncertainty = self.base_uncertainty
        
        # 距离越远不确定性越高
        uncertainty += target.distance * self.distance_uncertainty_factor
        
        # 不可见时不确定性增加
        if not target.visible:
            uncertainty += self.visibility_uncertainty_boost
        
        # 根据目标类型调整
        if target.target_type == 'small_boat':
            uncertainty *= 1.2  # 移动目标不确定性更高
        
        return min(1.0, uncertainty)
    
    def _generate_risk_grid(self) -> OccupancyGrid:
        """生成风险网格"""
        grid = OccupancyGrid()
        grid.header = Header()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = 'world'
        
        # 元数据
        grid.info = MapMetaData()
        grid.info.resolution = self.grid_resolution
        grid.info.width = self.grid_width
        grid.info.height = self.grid_height
        grid.info.origin = Pose()
        grid.info.origin.position.x = self.grid_origin_x
        grid.info.origin.position.y = self.grid_origin_y
        grid.info.origin.position.z = 0.0
        grid.info.origin.orientation.w = 1.0
        
        # 初始化网格 (0 = 无风险)
        risk_data = np.zeros((self.grid_height, self.grid_width), dtype=np.int8)
        
        # 为每个目标添加风险区域
        for target in self.current_targets:
            # 目标在网格中的位置
            gx = int((target.world_x - self.grid_origin_x) / self.grid_resolution)
            gy = int((target.world_y - self.grid_origin_y) / self.grid_resolution)
            
            # 风险影响半径 (网格单位)
            radius_cells = int(self.risk_radius / self.grid_resolution)
            
            # 在目标周围添加风险
            for dy in range(-radius_cells, radius_cells + 1):
                for dx in range(-radius_cells, radius_cells + 1):
                    nx, ny = gx + dx, gy + dy
                    if 0 <= nx < self.grid_width and 0 <= ny < self.grid_height:
                        dist = math.sqrt(dx * dx + dy * dy) * self.grid_resolution
                        if dist < self.risk_radius:
                            risk = self._calc_risk_at_distance(dist)
                            # 取最大风险
                            current = risk_data[ny, nx]
                            risk_data[ny, nx] = max(current, int(risk * 100))
        
        # 添加船体位置标记 (负值表示船)
        boat_gx = int((self.boat_pose['x'] - self.grid_origin_x) / self.grid_resolution)
        boat_gy = int((self.boat_pose['y'] - self.grid_origin_y) / self.grid_resolution)
        if 0 <= boat_gx < self.grid_width and 0 <= boat_gy < self.grid_height:
            risk_data[boat_gy, boat_gx] = -1
        
        grid.data = risk_data.flatten().tolist()
        return grid
    
    def _calc_risk_at_distance(self, distance: float) -> float:
        """计算距离对应的风险"""
        if distance < self.collision_radius:
            return 1.0
        elif distance > self.risk_radius:
            return 0.0
        else:
            return 1.0 - (distance - self.collision_radius) / (self.risk_radius - self.collision_radius)
    
    def _publish_risk(self):
        """发布风险数据"""
        if not self.current_targets:
            return
        
        # 发布风险网格
        grid = self._generate_risk_grid()
        self.risk_grid_pub.publish(grid)
        
        # 发布不确定性数据
        uncertainty_data = {
            'timestamp': datetime.now().isoformat(),
            'boat': self.boat_pose,
            'targets': [
                {
                    'id': t.target_id,
                    'type': t.target_type,
                    'distance': t.distance,
                    'bearing_deg': t.bearing_deg,
                    'risk_level': t.risk_level,
                    'uncertainty': t.uncertainty,
                    'visible': t.visible
                }
                for t in self.current_targets
            ],
            'summary': {
                'max_risk': max(t.risk_level for t in self.current_targets) if self.current_targets else 0,
                'avg_uncertainty': sum(t.uncertainty for t in self.current_targets) / len(self.current_targets) if self.current_targets else 0,
                'num_high_risk': sum(1 for t in self.current_targets if t.risk_level > 0.5),
                'num_visible': sum(1 for t in self.current_targets if t.visible)
            }
        }
        
        msg = String()
        msg.data = json.dumps(uncertainty_data, indent=2)
        self.uncertainty_pub.publish(msg)
        
        # 记录历史
        self.risk_history.append(uncertainty_data)
    
    def _export_csv(self):
        """导出风险数据CSV"""
        if not self.output_dir or not self.risk_history:
            return
        
        csv_path = os.path.join(self.output_dir, 'risk.csv')
        
        with open(csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                'timestamp', 'target_id', 'target_type',
                'distance', 'bearing_deg', 'risk_level', 
                'uncertainty', 'visible'
            ])
            
            for record in self.risk_history:
                for target in record.get('targets', []):
                    writer.writerow([
                        record['timestamp'],
                        target['id'],
                        target['type'],
                        f"{target['distance']:.2f}",
                        f"{target['bearing_deg']:.1f}",
                        f"{target['risk_level']:.3f}",
                        f"{target['uncertainty']:.3f}",
                        target['visible']
                    ])
        
        self.get_logger().info(f'Exported risk data to {csv_path}')
    
    def _shutdown_handler(self, signum, frame):
        """关闭处理"""
        self.get_logger().info('Shutting down, exporting risk data...')
        self._export_csv()
        sys.exit(0)


def main():
    import argparse
    parser = argparse.ArgumentParser(description='Risk Grid Publisher')
    parser.add_argument('--output-dir', type=str, default='/tmp/risk_output',
                        help='Output directory for risk.csv')
    args, _ = parser.parse_known_args()
    
    rclpy.init()
    node = RiskGridPublisher(args.output_dir)
    
    print(f"\n✅ Risk Grid Publisher running")
    print(f"   Output: {args.output_dir}")
    print(f"   Topics: /risk/grid, /uncertainty/targets")
    print(f"   Press Ctrl+C to stop and export\n")
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._export_csv()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except:
            pass


if __name__ == '__main__':
    main()
