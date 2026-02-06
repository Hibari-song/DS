#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX Target Spawner Node
=======================
ROS2 节点: 根据场景配置和种子生成目标物体

功能:
1. 读取场景配置 YAML
2. 使用 gz service 在 Gazebo 中生成目标
3. 发布 /scenario/targets 话题 (目标列表)
4. 提供 /spawn_targets 服务接口

Smoke Test (< 5 min):
    # Terminal 1: 启动仿真
    cd ~/vrx_ws && source install/setup.bash
    gz sim -r ~/vrx_ws/zihao_env/configs/perception_planning_scenario.sdf
    
    # Terminal 2: 运行节点
    cd ~/vrx_ws && source install/setup.bash
    python3 ~/vrx_ws/zihao_env/scripts/spawn_targets.py --scenario harbor --seed 42 --num 5
    
    # Terminal 3: 验证
    ros2 topic echo /scenario/targets
"""

import os
import sys
import yaml
import random
import math
import json
import subprocess
import time
import argparse
from dataclasses import dataclass, field
from typing import List, Dict, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Point


@dataclass
class Target:
    """目标数据结构"""
    id: str
    type: str
    model: str
    x: float
    y: float
    z: float
    yaw: float
    spawned: bool = False


class TargetSpawner(Node):
    """目标生成器 ROS2 节点"""
    
    def __init__(self, scenario_name: str, seed: int, num_targets: int):
        super().__init__('target_spawner')
        
        self.scenario_name = scenario_name
        self.seed = seed
        self.num_targets = num_targets
        self.targets: List[Target] = []
        
        # 配置路径
        self.base_dir = os.path.expanduser('~/vrx_ws/zihao_env')
        self.config_dir = os.path.join(self.base_dir, 'configs', 'scenarios')
        
        # 加载场景配置
        self.config = self._load_scenario_config()
        
        # 发布者: 目标列表
        self.targets_pub = self.create_publisher(String, '/scenario/targets', 10)
        
        # 定时发布目标列表
        self.timer = self.create_timer(1.0, self._publish_targets)
        
        # 初始化随机数生成器
        random.seed(self.seed)
        
        self.get_logger().info(f'TargetSpawner initialized: scenario={scenario_name}, seed={seed}, num={num_targets}')
    
    def _load_scenario_config(self) -> dict:
        """加载场景配置"""
        config_file = os.path.join(self.config_dir, f'{self.scenario_name}.yaml')
        
        if not os.path.exists(config_file):
            self.get_logger().error(f'Scenario config not found: {config_file}')
            # 使用默认配置
            return self._get_default_config()
        
        with open(config_file, 'r') as f:
            config = yaml.safe_load(f)
        
        self.get_logger().info(f'Loaded scenario config: {config_file}')
        return config
    
    def _get_default_config(self) -> dict:
        """默认配置"""
        return {
            'spawn_region': {
                'center_x': -460,
                'center_y': 162,
                'radius': 60,
                'min_distance': 8
            },
            'target_types': [
                {
                    'type': 'round_buoy',
                    'models': ['mb_round_buoy_orange'],
                    'weight': 1.0,
                    'z_offset': 0.0,
                    'fuel_uri': 'https://fuel.gazebosim.org/1.0/openrobotics/models/'
                }
            ]
        }
    
    def _generate_positions(self) -> List[tuple]:
        """生成不重叠的随机位置"""
        positions = []
        region = self.config['spawn_region']
        
        cx = region['center_x']
        cy = region['center_y']
        radius = region['radius']
        min_dist = region['min_distance']
        
        max_attempts = 100
        
        for _ in range(self.num_targets):
            for attempt in range(max_attempts):
                # 极坐标随机采样
                r = random.uniform(10, radius)
                theta = random.uniform(0, 2 * math.pi)
                
                x = cx + r * math.cos(theta)
                y = cy + r * math.sin(theta)
                
                # 检查与已有位置的距离
                valid = True
                for px, py in positions:
                    dist = math.sqrt((x - px)**2 + (y - py)**2)
                    if dist < min_dist:
                        valid = False
                        break
                
                if valid:
                    positions.append((x, y))
                    break
            else:
                self.get_logger().warn(f'Could not find valid position after {max_attempts} attempts')
        
        return positions
    
    def _select_target_type(self) -> dict:
        """按权重随机选择目标类型"""
        types = self.config['target_types']
        weights = [t.get('weight', 1.0) for t in types]
        total = sum(weights)
        weights = [w / total for w in weights]
        
        r = random.random()
        cumsum = 0
        for i, w in enumerate(weights):
            cumsum += w
            if r <= cumsum:
                return types[i]
        return types[-1]
    
    def generate_targets(self):
        """生成目标列表"""
        positions = self._generate_positions()
        
        for i, (x, y) in enumerate(positions):
            target_type = self._select_target_type()
            model = random.choice(target_type['models'])
            
            z = target_type.get('z_offset', 0.0)
            yaw = random.uniform(0, 2 * math.pi) if target_type.get('random_yaw', False) else 0.0
            
            target = Target(
                id=f'target_{i:03d}',
                type=target_type['type'],
                model=model,
                x=x,
                y=y,
                z=z,
                yaw=yaw
            )
            self.targets.append(target)
            self.get_logger().info(f'Generated target: {target.id} ({target.model}) at ({x:.1f}, {y:.1f})')
        
        return self.targets
    
    def spawn_targets_in_gazebo(self):
        """在 Gazebo 中生成目标"""
        spawned_count = 0
        
        for target in self.targets:
            success = self._spawn_single_target(target)
            if success:
                target.spawned = True
                spawned_count += 1
            time.sleep(0.5)  # 避免过快请求
        
        self.get_logger().info(f'Spawned {spawned_count}/{len(self.targets)} targets in Gazebo')
        return spawned_count
    
    def _spawn_single_target(self, target: Target) -> bool:
        """在 Gazebo 中生成单个目标"""
        # 查找模型URI
        target_type = None
        for tt in self.config['target_types']:
            if target.model in tt['models']:
                target_type = tt
                break
        
        if target_type is None:
            self.get_logger().error(f'Unknown model: {target.model}')
            return False
        
        # 构建 SDF 字符串
        fuel_uri = target_type.get('fuel_uri', '')
        
        if fuel_uri:
            # 从 Fuel 下载的模型
            model_uri = f'{fuel_uri}{target.model}'
            sdf_string = f'''<?xml version="1.0" ?>
<sdf version="1.9">
  <include>
    <name>{target.id}</name>
    <pose>{target.x} {target.y} {target.z} 0 0 {target.yaw}</pose>
    <uri>{model_uri}</uri>
  </include>
</sdf>'''
        else:
            # 本地模型 (如 roboboat)
            sdf_string = f'''<?xml version="1.0" ?>
<sdf version="1.9">
  <include>
    <name>{target.id}</name>
    <pose>{target.x} {target.y} {target.z} 0 0 {target.yaw}</pose>
    <uri>{target.model}</uri>
  </include>
</sdf>'''
        
        # 获取世界名称
        world_name = self._get_world_name()
        
        # 使用 gz service 生成
        cmd = [
            'gz', 'service', '-s', f'/world/{world_name}/create',
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000',
            '--req', f'sdf: "{sdf_string.replace(chr(10), " ").replace(chr(34), chr(92)+chr(34))}"'
        ]
        
        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            if result.returncode == 0 and 'true' in result.stdout.lower():
                self.get_logger().info(f'Spawned: {target.id}')
                return True
            else:
                self.get_logger().warn(f'Failed to spawn {target.id}: {result.stderr}')
                return False
        except Exception as e:
            self.get_logger().error(f'Spawn error: {e}')
            return False
    
    def _get_world_name(self) -> str:
        """获取当前 Gazebo 世界名称"""
        try:
            result = subprocess.run(
                ['gz', 'topic', '-l'],
                capture_output=True, text=True, timeout=5
            )
            for line in result.stdout.split('\n'):
                if '/world/' in line and '/control' in line:
                    # 格式: /world/xxx/control
                    parts = line.split('/')
                    for i, p in enumerate(parts):
                        if p == 'world' and i + 1 < len(parts):
                            return parts[i + 1]
        except:
            pass
        return 'perception_planning_world'  # 默认
    
    def _publish_targets(self):
        """发布目标列表"""
        targets_data = {
            'scenario': self.scenario_name,
            'seed': self.seed,
            'timestamp': time.time(),
            'targets': [
                {
                    'id': t.id,
                    'type': t.type,
                    'model': t.model,
                    'position': {'x': t.x, 'y': t.y, 'z': t.z},
                    'yaw': t.yaw,
                    'spawned': t.spawned
                }
                for t in self.targets
            ]
        }
        
        msg = String()
        msg.data = json.dumps(targets_data)
        self.targets_pub.publish(msg)
    
    def save_targets_to_file(self, output_dir: str):
        """保存目标列表到文件"""
        os.makedirs(output_dir, exist_ok=True)
        output_file = os.path.join(output_dir, 'targets.json')
        
        targets_data = {
            'scenario': self.scenario_name,
            'seed': self.seed,
            'num_targets': len(self.targets),
            'targets': [
                {
                    'id': t.id,
                    'type': t.type,
                    'model': t.model,
                    'x': t.x,
                    'y': t.y,
                    'z': t.z,
                    'yaw': t.yaw,
                    'spawned': t.spawned
                }
                for t in self.targets
            ]
        }
        
        with open(output_file, 'w') as f:
            json.dump(targets_data, f, indent=2)
        
        self.get_logger().info(f'Saved targets to: {output_file}')
        return output_file


def main():
    parser = argparse.ArgumentParser(description='VRX Target Spawner')
    parser.add_argument('--scenario', type=str, default='harbor', help='Scenario name')
    parser.add_argument('--seed', type=int, default=42, help='Random seed')
    parser.add_argument('--num', type=int, default=8, help='Number of targets')
    parser.add_argument('--output-dir', type=str, default=None, help='Output directory')
    parser.add_argument('--no-spawn', action='store_true', help='Skip spawning (only generate)')
    
    args = parser.parse_args()
    
    rclpy.init()
    
    spawner = TargetSpawner(
        scenario_name=args.scenario,
        seed=args.seed,
        num_targets=args.num
    )
    
    # 生成目标
    spawner.generate_targets()
    
    # 在 Gazebo 中生成
    if not args.no_spawn:
        spawner.spawn_targets_in_gazebo()
    
    # 保存到文件
    if args.output_dir:
        spawner.save_targets_to_file(args.output_dir)
    else:
        # 默认输出目录
        run_id = f'{args.scenario}_seed{args.seed}_{int(time.time())}'
        output_dir = os.path.expanduser(f'~/vrx_ws/zihao_env/outputs/{run_id}')
        spawner.save_targets_to_file(output_dir)
    
    # 运行节点 (持续发布目标话题)
    try:
        print('\n✅ Target spawner running. Press Ctrl+C to exit.')
        print(f'   Verify: ros2 topic echo /scenario/targets\n')
        rclpy.spin(spawner)
    except KeyboardInterrupt:
        pass
    finally:
        spawner.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
