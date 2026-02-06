#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Episode Analyzer - Iteration F
==============================
离线分析Episode数据，计算指标和生成图表

功能:
1. 读取 gt.csv, risk.csv, sensors.csv
2. 计算评估指标
3. 生成可视化图表
4. 输出分析报告

Smoke Test:
    cd ~/vrx_ws && source install/setup.bash
    python3 ~/vrx_ws/zihao_env/scripts/analyze_episode.py --input-dir /tmp/gt_test
"""

import os
import sys
import json
import csv
import argparse
from datetime import datetime
from typing import Dict, List, Any, Optional
from dataclasses import dataclass
import numpy as np

# 尝试导入可视化库
try:
    import matplotlib
    matplotlib.use('Agg')  # 无头模式
    import matplotlib.pyplot as plt
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False
    print("Warning: matplotlib not available, plots will be skipped")


@dataclass
class EpisodeMetrics:
    """Episode评估指标"""
    duration_sec: float = 0.0
    total_samples: int = 0
    
    # 目标统计
    num_targets: int = 0
    target_types: Dict[str, int] = None
    
    # 距离统计
    min_distance: float = float('inf')
    max_distance: float = 0.0
    avg_distance: float = 0.0
    
    # 风险统计
    max_risk: float = 0.0
    avg_risk: float = 0.0
    high_risk_time_ratio: float = 0.0  # 高风险时间占比
    
    # 不确定性统计
    avg_uncertainty: float = 0.0
    max_uncertainty: float = 0.0
    
    # 可见性统计
    visibility_ratio: float = 0.0  # 目标可见时间占比
    
    # 传感器统计
    sensor_frequencies: Dict[str, float] = None
    total_messages: int = 0
    
    def __post_init__(self):
        if self.target_types is None:
            self.target_types = {}
        if self.sensor_frequencies is None:
            self.sensor_frequencies = {}


class EpisodeAnalyzer:
    """Episode分析器"""
    
    def __init__(self, input_dir: str, output_dir: Optional[str] = None):
        self.input_dir = input_dir
        self.output_dir = output_dir or input_dir
        
        # 数据
        self.gt_data: List[Dict] = []
        self.risk_data: List[Dict] = []
        self.sensor_data: List[Dict] = []
        
        # 指标
        self.metrics = EpisodeMetrics()
    
    def load_data(self):
        """加载CSV数据"""
        # 加载GT数据
        gt_path = os.path.join(self.input_dir, 'gt.csv')
        if os.path.exists(gt_path):
            self.gt_data = self._load_csv(gt_path)
            print(f"Loaded {len(self.gt_data)} GT records")
        
        # 加载风险数据
        risk_path = os.path.join(self.input_dir, 'risk.csv')
        if os.path.exists(risk_path):
            self.risk_data = self._load_csv(risk_path)
            print(f"Loaded {len(self.risk_data)} risk records")
        
        # 加载传感器数据
        sensors_path = os.path.join(self.input_dir, 'sensors.csv')
        if os.path.exists(sensors_path):
            self.sensor_data = self._load_csv(sensors_path)
            print(f"Loaded {len(self.sensor_data)} sensor records")
        
        # 尝试加载JSON摘要
        summary_path = os.path.join(self.input_dir, 'recording_summary.json')
        if os.path.exists(summary_path):
            with open(summary_path, 'r') as f:
                self.recording_summary = json.load(f)
        else:
            self.recording_summary = {}
    
    def _load_csv(self, path: str) -> List[Dict]:
        """加载CSV文件"""
        data = []
        with open(path, 'r') as f:
            reader = csv.DictReader(f)
            for row in reader:
                data.append(row)
        return data
    
    def compute_metrics(self):
        """计算评估指标"""
        # 基本信息
        self.metrics.duration_sec = self.recording_summary.get('duration_sec', 0)
        self.metrics.total_samples = len(self.gt_data)
        
        # GT指标
        if self.gt_data:
            self._compute_gt_metrics()
        
        # 风险指标
        if self.risk_data:
            self._compute_risk_metrics()
        
        # 传感器指标
        if self.sensor_data:
            self._compute_sensor_metrics()
        
        return self.metrics
    
    def _compute_gt_metrics(self):
        """计算GT相关指标"""
        distances = []
        target_ids = set()
        target_types = {}
        visible_count = 0
        total_count = 0
        
        for row in self.gt_data:
            target_id = row.get('target_id', '')
            target_type = row.get('target_type', 'unknown')
            
            target_ids.add(target_id)
            target_types[target_type] = target_types.get(target_type, 0) + 1
            
            # 距离
            try:
                dist = float(row.get('range', row.get('distance', 0)))
                if dist > 0:
                    distances.append(dist)
            except:
                pass
            
            # 可见性
            visible = row.get('visible', 'False').lower() == 'true'
            if visible:
                visible_count += 1
            total_count += 1
        
        self.metrics.num_targets = len(target_ids)
        self.metrics.target_types = target_types
        
        if distances:
            self.metrics.min_distance = min(distances)
            self.metrics.max_distance = max(distances)
            self.metrics.avg_distance = sum(distances) / len(distances)
        
        if total_count > 0:
            self.metrics.visibility_ratio = visible_count / total_count
    
    def _compute_risk_metrics(self):
        """计算风险相关指标"""
        risks = []
        uncertainties = []
        high_risk_count = 0
        
        for row in self.risk_data:
            try:
                risk = float(row.get('risk_level', 0))
                risks.append(risk)
                if risk > 0.5:
                    high_risk_count += 1
                
                uncertainty = float(row.get('uncertainty', 0))
                uncertainties.append(uncertainty)
            except:
                pass
        
        if risks:
            self.metrics.max_risk = max(risks)
            self.metrics.avg_risk = sum(risks) / len(risks)
            self.metrics.high_risk_time_ratio = high_risk_count / len(risks)
        
        if uncertainties:
            self.metrics.avg_uncertainty = sum(uncertainties) / len(uncertainties)
            self.metrics.max_uncertainty = max(uncertainties)
    
    def _compute_sensor_metrics(self):
        """计算传感器相关指标"""
        for row in self.sensor_data:
            topic = row.get('topic', '')
            try:
                freq = float(row.get('frequency_hz', 0))
                self.metrics.sensor_frequencies[topic] = freq
                self.metrics.total_messages += int(row.get('msg_count', 0))
            except:
                pass
    
    def generate_plots(self):
        """生成可视化图表"""
        if not HAS_MATPLOTLIB:
            print("Skipping plots (matplotlib not available)")
            return
        
        os.makedirs(self.output_dir, exist_ok=True)
        
        # 图1: 距离和风险时间序列
        if self.gt_data or self.risk_data:
            self._plot_time_series()
        
        # 图2: 目标类型分布
        if self.metrics.target_types:
            self._plot_target_distribution()
        
        # 图3: 传感器频率
        if self.metrics.sensor_frequencies:
            self._plot_sensor_frequencies()
        
        # 图4: 风险统计
        if self.risk_data:
            self._plot_risk_histogram()
        
        print(f"Plots saved to {self.output_dir}")
    
    def _plot_time_series(self):
        """绘制时间序列图"""
        fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
        
        # 距离
        if self.gt_data:
            times = []
            distances = []
            for row in self.gt_data:
                try:
                    t = float(row.get('sim_time', row.get('elapsed_sec', 0)))
                    d = float(row.get('range', row.get('distance', 0)))
                    times.append(t)
                    distances.append(d)
                except:
                    pass
            
            if times:
                axes[0].plot(times, distances, 'b-', alpha=0.7, label='Distance')
                axes[0].set_ylabel('Distance (m)')
                axes[0].set_title('Target Distance Over Time')
                axes[0].legend()
                axes[0].grid(True, alpha=0.3)
        
        # 风险
        if self.risk_data:
            times = []
            risks = []
            for i, row in enumerate(self.risk_data):
                try:
                    times.append(i * 0.2)  # 假设5Hz
                    risks.append(float(row.get('risk_level', 0)))
                except:
                    pass
            
            if times:
                axes[1].fill_between(times, risks, alpha=0.5, color='red', label='Risk')
                axes[1].axhline(y=0.5, color='orange', linestyle='--', label='High Risk Threshold')
                axes[1].set_ylabel('Risk Level')
                axes[1].set_xlabel('Time (s)')
                axes[1].set_title('Risk Level Over Time')
                axes[1].legend()
                axes[1].grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(os.path.join(self.output_dir, 'time_series.png'), dpi=150)
        plt.close()
    
    def _plot_target_distribution(self):
        """绘制目标类型分布"""
        fig, ax = plt.subplots(figsize=(8, 6))
        
        types = list(self.metrics.target_types.keys())
        counts = list(self.metrics.target_types.values())
        
        colors = plt.cm.Set3(np.linspace(0, 1, len(types)))
        ax.bar(types, counts, color=colors)
        ax.set_xlabel('Target Type')
        ax.set_ylabel('Count')
        ax.set_title('Target Type Distribution')
        
        plt.tight_layout()
        plt.savefig(os.path.join(self.output_dir, 'target_distribution.png'), dpi=150)
        plt.close()
    
    def _plot_sensor_frequencies(self):
        """绘制传感器频率"""
        fig, ax = plt.subplots(figsize=(10, 6))
        
        topics = [t.split('/')[-1] for t in self.metrics.sensor_frequencies.keys()]
        freqs = list(self.metrics.sensor_frequencies.values())
        
        if topics:
            y_pos = np.arange(len(topics))
            ax.barh(y_pos, freqs, color='steelblue')
            ax.set_yticks(y_pos)
            ax.set_yticklabels(topics)
            ax.set_xlabel('Frequency (Hz)')
            ax.set_title('Sensor Topic Frequencies')
            
            plt.tight_layout()
            plt.savefig(os.path.join(self.output_dir, 'sensor_frequencies.png'), dpi=150)
        plt.close()
    
    def _plot_risk_histogram(self):
        """绘制风险直方图"""
        fig, ax = plt.subplots(figsize=(8, 6))
        
        risks = [float(row.get('risk_level', 0)) for row in self.risk_data]
        
        ax.hist(risks, bins=20, color='coral', edgecolor='black', alpha=0.7)
        ax.axvline(x=0.5, color='red', linestyle='--', linewidth=2, label='High Risk Threshold')
        ax.set_xlabel('Risk Level')
        ax.set_ylabel('Frequency')
        ax.set_title('Risk Level Distribution')
        ax.legend()
        
        plt.tight_layout()
        plt.savefig(os.path.join(self.output_dir, 'risk_histogram.png'), dpi=150)
        plt.close()
    
    def generate_report(self) -> str:
        """生成文本报告"""
        report = []
        report.append("=" * 60)
        report.append("Episode Analysis Report")
        report.append("=" * 60)
        report.append(f"Input Directory: {self.input_dir}")
        report.append(f"Analysis Time: {datetime.now().isoformat()}")
        report.append("")
        
        report.append("--- General ---")
        report.append(f"Duration: {self.metrics.duration_sec:.1f} seconds")
        report.append(f"Total Samples: {self.metrics.total_samples}")
        report.append("")
        
        report.append("--- Targets ---")
        report.append(f"Number of Targets: {self.metrics.num_targets}")
        for t_type, count in self.metrics.target_types.items():
            report.append(f"  - {t_type}: {count}")
        report.append(f"Visibility Ratio: {self.metrics.visibility_ratio:.1%}")
        report.append("")
        
        report.append("--- Distance ---")
        report.append(f"Min Distance: {self.metrics.min_distance:.2f} m")
        report.append(f"Max Distance: {self.metrics.max_distance:.2f} m")
        report.append(f"Avg Distance: {self.metrics.avg_distance:.2f} m")
        report.append("")
        
        report.append("--- Risk ---")
        report.append(f"Max Risk: {self.metrics.max_risk:.3f}")
        report.append(f"Avg Risk: {self.metrics.avg_risk:.3f}")
        report.append(f"High Risk Time Ratio: {self.metrics.high_risk_time_ratio:.1%}")
        report.append("")
        
        report.append("--- Uncertainty ---")
        report.append(f"Avg Uncertainty: {self.metrics.avg_uncertainty:.3f}")
        report.append(f"Max Uncertainty: {self.metrics.max_uncertainty:.3f}")
        report.append("")
        
        report.append("--- Sensors ---")
        report.append(f"Total Messages: {self.metrics.total_messages}")
        for topic, freq in self.metrics.sensor_frequencies.items():
            report.append(f"  {topic}: {freq:.1f} Hz")
        
        report.append("")
        report.append("=" * 60)
        
        return "\n".join(report)
    
    def save_report(self):
        """保存报告"""
        report = self.generate_report()
        
        # 保存文本报告
        report_path = os.path.join(self.output_dir, 'analysis_report.txt')
        with open(report_path, 'w') as f:
            f.write(report)
        
        # 保存JSON格式指标
        metrics_path = os.path.join(self.output_dir, 'metrics.json')
        metrics_dict = {
            'duration_sec': self.metrics.duration_sec,
            'total_samples': self.metrics.total_samples,
            'num_targets': self.metrics.num_targets,
            'target_types': self.metrics.target_types,
            'min_distance': self.metrics.min_distance if self.metrics.min_distance != float('inf') else None,
            'max_distance': self.metrics.max_distance,
            'avg_distance': self.metrics.avg_distance,
            'max_risk': self.metrics.max_risk,
            'avg_risk': self.metrics.avg_risk,
            'high_risk_time_ratio': self.metrics.high_risk_time_ratio,
            'avg_uncertainty': self.metrics.avg_uncertainty,
            'max_uncertainty': self.metrics.max_uncertainty,
            'visibility_ratio': self.metrics.visibility_ratio,
            'sensor_frequencies': self.metrics.sensor_frequencies,
            'total_messages': self.metrics.total_messages
        }
        with open(metrics_path, 'w') as f:
            json.dump(metrics_dict, f, indent=2)
        
        print(f"Report saved to {report_path}")
        print(f"Metrics saved to {metrics_path}")
        
        return report


def main():
    parser = argparse.ArgumentParser(description='Episode Analyzer')
    parser.add_argument('--input-dir', type=str, required=True,
                        help='Input directory with gt.csv, risk.csv, sensors.csv')
    parser.add_argument('--output-dir', type=str, default=None,
                        help='Output directory for plots and report')
    parser.add_argument('--no-plots', action='store_true',
                        help='Skip plot generation')
    args = parser.parse_args()
    
    print(f"\n📊 Episode Analyzer")
    print(f"   Input: {args.input_dir}\n")
    
    analyzer = EpisodeAnalyzer(args.input_dir, args.output_dir)
    
    # 加载数据
    analyzer.load_data()
    
    # 计算指标
    analyzer.compute_metrics()
    
    # 生成图表
    if not args.no_plots and HAS_MATPLOTLIB:
        analyzer.generate_plots()
    
    # 生成并打印报告
    report = analyzer.save_report()
    print(report)


if __name__ == '__main__':
    main()
