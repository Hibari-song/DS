#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX 航点任务管理系统
用于发布航点、监控任务进度、评估规划算法
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Path
from std_msgs.msg import String, Float64, Bool
from sensor_msgs.msg import NavSatFix
import json
import math
import time
import threading


class WaypointManager(Node):
    """航点任务管理器"""
    
    def __init__(self):
        super().__init__('waypoint_manager')
        
        # 参数
        self.declare_parameter('waypoint_file', '')
        self.declare_parameter('arrival_threshold', 5.0)  # 到达阈值(米)
        
        # 航点列表 (世界坐标 x, y)
        self.waypoints = []
        self.current_waypoint_idx = 0
        self.mission_active = False
        self.mission_start_time = None
        
        # 当前位置
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_lat = 0.0
        self.current_lon = 0.0
        
        # 统计数据
        self.total_distance = 0.0
        self.waypoints_reached = 0
        self.collisions = 0
        self.trajectory = []
        
        # 发布者
        self.waypoint_pub = self.create_publisher(PoseStamped, '/waypoint/current', 10)
        self.path_pub = self.create_publisher(Path, '/waypoint/path', 10)
        self.status_pub = self.create_publisher(String, '/waypoint/status', 10)
        self.progress_pub = self.create_publisher(Float64, '/waypoint/progress', 10)
        
        # 订阅者
        self.gps_sub = self.create_subscription(
            NavSatFix, '/wamv/sensors/gps/gps/fix', 
            self.gps_callback, 10)
        
        # 定时器
        self.timer = self.create_timer(0.5, self.update_mission)
        self.publish_timer = self.create_timer(1.0, self.publish_status)
        
        # 默认航点 (感知规划验证航线)
        self.load_default_waypoints()
        
        self.get_logger().info('航点任务管理器已启动')
        self.get_logger().info(f'已加载 {len(self.waypoints)} 个航点')
        self.get_logger().info('使用 /waypoint/start 话题启动任务')
    
    def load_default_waypoints(self):
        """加载默认航点 - 穿越障碍物区域"""
        # 航点坐标 (x, y) - 世界坐标系
        # 从起点穿过浮标阵列到达终点
        self.waypoints = [
            {'x': -500, 'y': 163, 'name': '起点'},
            {'x': -470, 'y': 163, 'name': '航点1 - 进入航道'},
            {'x': -450, 'y': 163, 'name': '航点2 - 障碍区入口'},
            {'x': -430, 'y': 162, 'name': '航点3 - 障碍区中段'},
            {'x': -410, 'y': 161, 'name': '航点4 - 障碍区出口'},
            {'x': -380, 'y': 163, 'name': '航点5 - 接近终点'},
            {'x': -360, 'y': 163, 'name': '终点 - 橙色浮标'},
        ]
    
    def gps_callback(self, msg):
        """GPS数据回调 - 转换为世界坐标"""
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude
        
        # 简化的经纬度转世界坐标 (基于悉尼赛艇中心)
        # 参考点: lat=-33.724223, lon=150.679736 对应 (0, 0)
        ref_lat = -33.724223
        ref_lon = 150.679736
        
        # 每度约111km纬度, 经度需要乘以cos(lat)
        lat_m = (msg.latitude - ref_lat) * 111000
        lon_m = (msg.longitude - ref_lon) * 111000 * math.cos(math.radians(ref_lat))
        
        # 更新轨迹
        if self.mission_active:
            old_x, old_y = self.current_x, self.current_y
            self.current_x = lon_m
            self.current_y = lat_m
            
            dist = math.sqrt((self.current_x - old_x)**2 + (self.current_y - old_y)**2)
            if dist < 10:  # 过滤异常跳跃
                self.total_distance += dist
            
            self.trajectory.append({
                'x': self.current_x, 
                'y': self.current_y, 
                'time': time.time()
            })
    
    def update_mission(self):
        """更新任务状态"""
        if not self.mission_active or self.current_waypoint_idx >= len(self.waypoints):
            return
        
        wp = self.waypoints[self.current_waypoint_idx]
        dist = math.sqrt((self.current_x - wp['x'])**2 + (self.current_y - wp['y'])**2)
        
        threshold = self.get_parameter('arrival_threshold').value
        
        if dist < threshold:
            self.get_logger().info(f"✅ 到达航点: {wp['name']}")
            self.waypoints_reached += 1
            self.current_waypoint_idx += 1
            
            if self.current_waypoint_idx >= len(self.waypoints):
                self.complete_mission()
            else:
                self.publish_current_waypoint()
    
    def start_mission(self):
        """启动任务"""
        self.mission_active = True
        self.mission_start_time = time.time()
        self.current_waypoint_idx = 0
        self.total_distance = 0.0
        self.waypoints_reached = 0
        self.trajectory = []
        
        self.get_logger().info('🚀 任务已启动!')
        self.publish_current_waypoint()
        self.publish_path()
    
    def complete_mission(self):
        """完成任务"""
        self.mission_active = False
        duration = time.time() - self.mission_start_time
        
        self.get_logger().info('='*50)
        self.get_logger().info('🎉 任务完成!')
        self.get_logger().info(f'   总耗时: {duration:.1f} 秒')
        self.get_logger().info(f'   总里程: {self.total_distance:.1f} 米')
        self.get_logger().info(f'   平均速度: {self.total_distance/duration:.2f} m/s')
        self.get_logger().info(f'   航点完成: {self.waypoints_reached}/{len(self.waypoints)}')
        self.get_logger().info('='*50)
        
        # 保存结果
        self.save_results(duration)
    
    def save_results(self, duration):
        """保存任务结果"""
        import os
        result = {
            'mission_time': duration,
            'total_distance': self.total_distance,
            'avg_speed': self.total_distance / duration if duration > 0 else 0,
            'waypoints_total': len(self.waypoints),
            'waypoints_reached': self.waypoints_reached,
            'trajectory': self.trajectory[-100:],  # 只保存最后100个点
            'timestamp': time.strftime('%Y-%m-%d %H:%M:%S')
        }
        
        result_dir = os.path.expanduser('~/vrx_ws/zihao_env/results')
        os.makedirs(result_dir, exist_ok=True)
        
        filename = f"{result_dir}/mission_{time.strftime('%Y%m%d_%H%M%S')}.json"
        with open(filename, 'w') as f:
            json.dump(result, f, indent=2)
        
        self.get_logger().info(f'📁 结果已保存: {filename}')
    
    def publish_current_waypoint(self):
        """发布当前目标航点"""
        if self.current_waypoint_idx >= len(self.waypoints):
            return
        
        wp = self.waypoints[self.current_waypoint_idx]
        
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.pose.position.x = float(wp['x'])
        msg.pose.position.y = float(wp['y'])
        msg.pose.position.z = 0.0
        
        self.waypoint_pub.publish(msg)
        self.get_logger().info(f"📍 当前目标: {wp['name']} ({wp['x']}, {wp['y']})")
    
    def publish_path(self):
        """发布完整航点路径"""
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        
        for wp in self.waypoints:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(wp['x'])
            pose.pose.position.y = float(wp['y'])
            msg.poses.append(pose)
        
        self.path_pub.publish(msg)
    
    def publish_status(self):
        """发布任务状态"""
        if not self.mission_active:
            status = "IDLE"
            progress = 0.0
        else:
            status = f"航行中 - 目标: {self.waypoints[self.current_waypoint_idx]['name']}"
            progress = self.current_waypoint_idx / len(self.waypoints) * 100
        
        self.status_pub.publish(String(data=status))
        self.progress_pub.publish(Float64(data=progress))


def main(args=None):
    rclpy.init(args=args)
    
    node = WaypointManager()
    
    # 自动启动任务 (3秒后)
    def delayed_start():
        time.sleep(3)
        node.start_mission()
    
    threading.Thread(target=delayed_start, daemon=True).start()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
