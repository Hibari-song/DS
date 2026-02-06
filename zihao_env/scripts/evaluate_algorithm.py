#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VRX 感知与规划算法评估脚本
评估指标: 定位精度、规划成功率、避障性能、时间效率
"""

import os
import json
import math
import numpy as np
from datetime import datetime
import matplotlib.pyplot as plt
import matplotlib
matplotlib.use('Agg')  # 非交互式后端


class PerceptionPlanningEvaluator:
    """感知与规划评估器"""
    
    def __init__(self, results_dir=None):
        if results_dir is None:
            results_dir = os.path.expanduser('~/vrx_ws/zihao_env/results')
        self.results_dir = results_dir
        os.makedirs(results_dir, exist_ok=True)
        
        # 评估结果
        self.metrics = {}
    
    def evaluate_localization(self, estimated_trajectory, ground_truth):
        """
        评估定位精度
        
        Args:
            estimated_trajectory: 估计轨迹 [(x, y, t), ...]
            ground_truth: 真值轨迹 [(x, y, t), ...]
        
        Returns:
            dict: 定位精度指标
        """
        if len(estimated_trajectory) == 0 or len(ground_truth) == 0:
            return {'error': 'Empty trajectory'}
        
        # 时间对齐
        errors = []
        for est in estimated_trajectory:
            # 找最近时间的真值
            closest_gt = min(ground_truth, key=lambda g: abs(g['time'] - est['time']))
            
            error = math.sqrt(
                (est['x'] - closest_gt['x'])**2 + 
                (est['y'] - closest_gt['y'])**2
            )
            errors.append(error)
        
        errors = np.array(errors)
        
        metrics = {
            'rmse': float(np.sqrt(np.mean(errors**2))),
            'mae': float(np.mean(errors)),
            'max_error': float(np.max(errors)),
            'std': float(np.std(errors)),
            'median': float(np.median(errors)),
            '95_percentile': float(np.percentile(errors, 95)),
            'sample_count': len(errors)
        }
        
        self.metrics['localization'] = metrics
        return metrics
    
    def evaluate_planning(self, trajectory, waypoints, obstacles):
        """
        评估路径规划性能
        
        Args:
            trajectory: 实际轨迹 [(x, y), ...]
            waypoints: 航点列表 [(x, y), ...]
            obstacles: 障碍物列表 [(x, y, radius), ...]
        
        Returns:
            dict: 规划性能指标
        """
        if len(trajectory) < 2:
            return {'error': 'Trajectory too short'}
        
        # 1. 路径长度
        path_length = 0
        for i in range(1, len(trajectory)):
            dx = trajectory[i]['x'] - trajectory[i-1]['x']
            dy = trajectory[i]['y'] - trajectory[i-1]['y']
            path_length += math.sqrt(dx**2 + dy**2)
        
        # 2. 最优路径长度 (航点之间直线距离)
        optimal_length = 0
        for i in range(1, len(waypoints)):
            dx = waypoints[i]['x'] - waypoints[i-1]['x']
            dy = waypoints[i]['y'] - waypoints[i-1]['y']
            optimal_length += math.sqrt(dx**2 + dy**2)
        
        # 3. 路径效率
        path_efficiency = optimal_length / path_length if path_length > 0 else 0
        
        # 4. 航点到达率
        waypoints_reached = 0
        threshold = 5.0  # 到达阈值
        for wp in waypoints:
            for pt in trajectory:
                dist = math.sqrt((pt['x'] - wp['x'])**2 + (pt['y'] - wp['y'])**2)
                if dist < threshold:
                    waypoints_reached += 1
                    break
        
        waypoint_success_rate = waypoints_reached / len(waypoints) if waypoints else 0
        
        # 5. 碰撞检测
        collisions = 0
        min_obstacle_dist = float('inf')
        for pt in trajectory:
            for obs in obstacles:
                dist = math.sqrt((pt['x'] - obs['x'])**2 + (pt['y'] - obs['y'])**2)
                dist_to_surface = dist - obs.get('radius', 1.0)
                min_obstacle_dist = min(min_obstacle_dist, dist_to_surface)
                if dist_to_surface < 0:
                    collisions += 1
        
        # 6. 路径平滑度 (曲率变化)
        curvatures = []
        for i in range(1, len(trajectory) - 1):
            p1 = trajectory[i-1]
            p2 = trajectory[i]
            p3 = trajectory[i+1]
            
            # 计算曲率 (三点外接圆半径的倒数)
            a = math.sqrt((p2['x']-p1['x'])**2 + (p2['y']-p1['y'])**2)
            b = math.sqrt((p3['x']-p2['x'])**2 + (p3['y']-p2['y'])**2)
            c = math.sqrt((p3['x']-p1['x'])**2 + (p3['y']-p1['y'])**2)
            
            s = (a + b + c) / 2
            area = s * (s-a) * (s-b) * (s-c)
            if area > 0 and a*b*c > 0:
                R = (a * b * c) / (4 * math.sqrt(area))
                curvatures.append(1/R if R > 0 else 0)
        
        smoothness = np.std(curvatures) if curvatures else 0
        
        metrics = {
            'path_length': path_length,
            'optimal_length': optimal_length,
            'path_efficiency': path_efficiency,
            'waypoints_total': len(waypoints),
            'waypoints_reached': waypoints_reached,
            'waypoint_success_rate': waypoint_success_rate,
            'collision_count': collisions,
            'min_obstacle_distance': min_obstacle_dist if min_obstacle_dist != float('inf') else -1,
            'path_smoothness': smoothness
        }
        
        self.metrics['planning'] = metrics
        return metrics
    
    def evaluate_perception(self, detections, ground_truth_objects):
        """
        评估感知性能 (目标检测)
        
        Args:
            detections: 检测结果 [{class, x, y, confidence}, ...]
            ground_truth_objects: 真值目标 [{class, x, y}, ...]
        
        Returns:
            dict: 感知性能指标
        """
        if not detections and not ground_truth_objects:
            return {'error': 'No data'}
        
        # 匹配检测与真值
        match_threshold = 3.0  # 米
        
        true_positives = 0
        false_positives = 0
        matched_gt = set()
        
        for det in detections:
            matched = False
            for i, gt in enumerate(ground_truth_objects):
                if i in matched_gt:
                    continue
                dist = math.sqrt((det['x'] - gt['x'])**2 + (det['y'] - gt['y'])**2)
                if dist < match_threshold:
                    true_positives += 1
                    matched_gt.add(i)
                    matched = True
                    break
            if not matched:
                false_positives += 1
        
        false_negatives = len(ground_truth_objects) - len(matched_gt)
        
        precision = true_positives / (true_positives + false_positives) if (true_positives + false_positives) > 0 else 0
        recall = true_positives / (true_positives + false_negatives) if (true_positives + false_negatives) > 0 else 0
        f1_score = 2 * precision * recall / (precision + recall) if (precision + recall) > 0 else 0
        
        metrics = {
            'true_positives': true_positives,
            'false_positives': false_positives,
            'false_negatives': false_negatives,
            'precision': precision,
            'recall': recall,
            'f1_score': f1_score,
            'total_detections': len(detections),
            'total_ground_truth': len(ground_truth_objects)
        }
        
        self.metrics['perception'] = metrics
        return metrics
    
    def evaluate_timing(self, timestamps):
        """
        评估时间效率
        
        Args:
            timestamps: 各阶段时间戳 {stage_name: [start, end]}
        
        Returns:
            dict: 时间效率指标
        """
        metrics = {}
        total_time = 0
        
        for stage, times in timestamps.items():
            if len(times) >= 2:
                duration = times[1] - times[0]
                metrics[f'{stage}_time'] = duration
                total_time += duration
        
        metrics['total_time'] = total_time
        self.metrics['timing'] = metrics
        return metrics
    
    def generate_report(self, output_file=None):
        """
        生成评估报告
        
        Args:
            output_file: 输出文件路径
        
        Returns:
            str: 报告内容
        """
        report = []
        report.append("=" * 60)
        report.append("  VRX 感知与规划算法评估报告")
        report.append(f"  生成时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
        report.append("=" * 60)
        report.append("")
        
        # 定位评估
        if 'localization' in self.metrics:
            loc = self.metrics['localization']
            report.append("📍 定位精度评估")
            report.append("-" * 40)
            report.append(f"  RMSE:         {loc.get('rmse', 'N/A'):.3f} m")
            report.append(f"  MAE:          {loc.get('mae', 'N/A'):.3f} m")
            report.append(f"  最大误差:     {loc.get('max_error', 'N/A'):.3f} m")
            report.append(f"  标准差:       {loc.get('std', 'N/A'):.3f} m")
            report.append(f"  95%分位数:    {loc.get('95_percentile', 'N/A'):.3f} m")
            report.append("")
        
        # 规划评估
        if 'planning' in self.metrics:
            plan = self.metrics['planning']
            report.append("🛤️ 路径规划评估")
            report.append("-" * 40)
            report.append(f"  实际路径长度: {plan.get('path_length', 'N/A'):.1f} m")
            report.append(f"  最优路径长度: {plan.get('optimal_length', 'N/A'):.1f} m")
            report.append(f"  路径效率:     {plan.get('path_efficiency', 0)*100:.1f}%")
            report.append(f"  航点成功率:   {plan.get('waypoint_success_rate', 0)*100:.1f}%")
            report.append(f"  碰撞次数:     {plan.get('collision_count', 'N/A')}")
            report.append(f"  最小障碍距离: {plan.get('min_obstacle_distance', 'N/A'):.2f} m")
            report.append(f"  路径平滑度:   {plan.get('path_smoothness', 'N/A'):.4f}")
            report.append("")
        
        # 感知评估
        if 'perception' in self.metrics:
            perc = self.metrics['perception']
            report.append("👁️ 感知性能评估")
            report.append("-" * 40)
            report.append(f"  精确率:       {perc.get('precision', 0)*100:.1f}%")
            report.append(f"  召回率:       {perc.get('recall', 0)*100:.1f}%")
            report.append(f"  F1分数:       {perc.get('f1_score', 0)*100:.1f}%")
            report.append(f"  TP/FP/FN:     {perc.get('true_positives', 0)}/{perc.get('false_positives', 0)}/{perc.get('false_negatives', 0)}")
            report.append("")
        
        # 时间评估
        if 'timing' in self.metrics:
            time_metrics = self.metrics['timing']
            report.append("⏱️ 时间效率评估")
            report.append("-" * 40)
            for key, value in time_metrics.items():
                report.append(f"  {key}: {value:.2f} s")
            report.append("")
        
        report.append("=" * 60)
        
        report_text = "\n".join(report)
        
        # 保存报告
        if output_file is None:
            output_file = f"{self.results_dir}/eval_report_{datetime.now().strftime('%Y%m%d_%H%M%S')}.txt"
        
        with open(output_file, 'w', encoding='utf-8') as f:
            f.write(report_text)
        
        print(report_text)
        print(f"\n📁 报告已保存: {output_file}")
        
        return report_text
    
    def plot_trajectory(self, trajectory, waypoints=None, obstacles=None, output_file=None):
        """
        绘制轨迹图
        """
        fig, ax = plt.subplots(figsize=(12, 8))
        
        # 绘制轨迹
        if trajectory:
            x = [p['x'] for p in trajectory]
            y = [p['y'] for p in trajectory]
            ax.plot(x, y, 'b-', linewidth=2, label='实际轨迹')
            ax.scatter(x[0], y[0], c='green', s=100, marker='o', label='起点', zorder=5)
            ax.scatter(x[-1], y[-1], c='red', s=100, marker='s', label='终点', zorder=5)
        
        # 绘制航点
        if waypoints:
            wx = [p['x'] for p in waypoints]
            wy = [p['y'] for p in waypoints]
            ax.scatter(wx, wy, c='orange', s=80, marker='^', label='航点', zorder=4)
            ax.plot(wx, wy, 'g--', linewidth=1, alpha=0.5, label='规划路径')
        
        # 绘制障碍物
        if obstacles:
            for obs in obstacles:
                circle = plt.Circle((obs['x'], obs['y']), obs.get('radius', 1), 
                                   color='red', alpha=0.3)
                ax.add_patch(circle)
        
        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        ax.set_title('VRX 轨迹分析')
        ax.legend()
        ax.grid(True, alpha=0.3)
        ax.set_aspect('equal')
        
        if output_file is None:
            output_file = f"{self.results_dir}/trajectory_{datetime.now().strftime('%Y%m%d_%H%M%S')}.png"
        
        plt.savefig(output_file, dpi=150, bbox_inches='tight')
        plt.close()
        
        print(f"📊 轨迹图已保存: {output_file}")
        return output_file
    
    def save_metrics(self, output_file=None):
        """保存评估指标为JSON"""
        if output_file is None:
            output_file = f"{self.results_dir}/metrics_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
        
        with open(output_file, 'w') as f:
            json.dump(self.metrics, f, indent=2)
        
        print(f"📁 指标已保存: {output_file}")
        return output_file


def demo_evaluation():
    """演示评估功能"""
    evaluator = PerceptionPlanningEvaluator()
    
    # 模拟数据
    trajectory = [
        {'x': -500, 'y': 163, 'time': 0},
        {'x': -490, 'y': 163.5, 'time': 1},
        {'x': -480, 'y': 163.2, 'time': 2},
        {'x': -470, 'y': 163.8, 'time': 3},
        {'x': -460, 'y': 163, 'time': 4},
        {'x': -450, 'y': 162.5, 'time': 5},
        {'x': -440, 'y': 163.2, 'time': 6},
        {'x': -430, 'y': 162, 'time': 7},
        {'x': -420, 'y': 162.8, 'time': 8},
        {'x': -410, 'y': 161.5, 'time': 9},
        {'x': -400, 'y': 162, 'time': 10},
        {'x': -390, 'y': 163, 'time': 11},
        {'x': -380, 'y': 163.5, 'time': 12},
        {'x': -370, 'y': 163, 'time': 13},
        {'x': -360, 'y': 163, 'time': 14},
    ]
    
    ground_truth = trajectory.copy()  # 假设完美定位
    
    waypoints = [
        {'x': -500, 'y': 163, 'name': '起点'},
        {'x': -450, 'y': 163, 'name': '航点1'},
        {'x': -400, 'y': 162, 'name': '航点2'},
        {'x': -360, 'y': 163, 'name': '终点'},
    ]
    
    obstacles = [
        {'x': -460, 'y': 162, 'radius': 2},
        {'x': -440, 'y': 165, 'radius': 2},
        {'x': -435, 'y': 160, 'radius': 2},
        {'x': -410, 'y': 163, 'radius': 2},
    ]
    
    # 执行评估
    print("\n🔍 开始评估...\n")
    
    evaluator.evaluate_localization(trajectory, ground_truth)
    evaluator.evaluate_planning(trajectory, waypoints, obstacles)
    
    # 生成报告
    evaluator.generate_report()
    evaluator.plot_trajectory(trajectory, waypoints, obstacles)
    evaluator.save_metrics()


if __name__ == '__main__':
    demo_evaluation()
