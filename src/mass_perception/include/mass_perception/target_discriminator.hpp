/**
 * @file target_discriminator.hpp
 * @brief Dynamic Target Discriminator - Wave vs Real Target
 * 
 * 动态目标辨识器
 * 通过时序分析区分真实目标与海浪干扰
 * 
 * @author Song Zihao
 * @date 2025-01
 */

#ifndef MASS_PERCEPTION_TARGET_DISCRIMINATOR_HPP_
#define MASS_PERCEPTION_TARGET_DISCRIMINATOR_HPP_

#include <vector>
#include <deque>
#include <map>
#include <cmath>
#include <algorithm>
#include <Eigen/Dense>
#include "mass_perception/evidence_theory.hpp"
#include "mass_perception/grid_map.hpp"

namespace mass_perception {

/**
 * @brief 目标状态
 */
enum class TargetStatus {
    UNKNOWN,        // 未知
    WAVE,           // 海浪干扰
    CANDIDATE,      // 候选目标
    CONFIRMED,      // 确认目标
    LOST            // 丢失目标
};

/**
 * @brief 目标跟踪状态
 */
struct TrackedTarget {
    int id;
    Eigen::Vector3d position;      // 当前位置
    Eigen::Vector3d velocity;      // 速度估计
    double heading;                // 航向
    TargetStatus status;
    int consecutive_detections;    // 连续检测次数
    int consecutive_misses;        // 连续丢失次数
    double confidence;             // 综合置信度
    double stability_score;        // 稳定性分数
    std::deque<Eigen::Vector3d> trajectory;  // 历史轨迹
    std::deque<double> occupied_history;     // 占用概率历史
    
    static constexpr int MAX_TRAJECTORY = 100;
    static constexpr int MAX_HISTORY = 50;
    
    TrackedTarget()
        : id(-1),
          heading(0.0),
          status(TargetStatus::UNKNOWN),
          consecutive_detections(0),
          consecutive_misses(0),
          confidence(0.5),
          stability_score(0.5) {}
    
    void updatePosition(const Eigen::Vector3d& pos) {
        // 计算速度
        if (!trajectory.empty()) {
            velocity = pos - trajectory.back();
        }
        
        // 计算航向
        if (velocity.head<2>().norm() > 0.1) {
            heading = std::atan2(velocity.y(), velocity.x());
        }
        
        position = pos;
        trajectory.push_back(pos);
        if (trajectory.size() > MAX_TRAJECTORY) {
            trajectory.pop_front();
        }
    }
    
    void addOccupiedSample(double occupied) {
        occupied_history.push_back(occupied);
        if (occupied_history.size() > MAX_HISTORY) {
            occupied_history.pop_front();
        }
    }
};

/**
 * @brief 海浪特征分析器
 * 基于物理模型分析海浪的时空特性
 */
class WaveAnalyzer {
public:
    /**
     * @brief 分析栅格单元是否为海浪干扰
     * 
     * 海浪特征：
     * 1. 周期性变化 (波浪周期通常2-10秒)
     * 2. 空间相关性 (相邻区域相似变化)
     * 3. 高频振荡
     * 
     * @param occupied_history 占用概率历史
     * @return 海浪概率 (0-1)
     */
    static double analyzeWaveProbability(const std::deque<double>& occupied_history) {
        if (occupied_history.size() < 10) return 0.5;
        
        // 1. 计算变化频率
        int crossings = 0;
        double mean = 0.0;
        for (double v : occupied_history) mean += v;
        mean /= occupied_history.size();
        
        bool above = occupied_history[0] > mean;
        for (size_t i = 1; i < occupied_history.size(); ++i) {
            bool current_above = occupied_history[i] > mean;
            if (current_above != above) {
                crossings++;
                above = current_above;
            }
        }
        
        // 高频振荡特征 - 海浪通常有较高的振荡频率
        double frequency_score = std::min(1.0, crossings / 15.0);
        
        // 2. 计算标准差
        double variance = 0.0;
        for (double v : occupied_history) {
            variance += (v - mean) * (v - mean);
        }
        variance /= occupied_history.size();
        double std_dev = std::sqrt(variance);
        
        // 海浪通常有中等偏高的方差
        double variance_score = 0.0;
        if (std_dev > 0.15 && std_dev < 0.4) {
            variance_score = 1.0 - std::abs(std_dev - 0.25) * 4;
        }
        
        // 3. 检测周期性 (简化的自相关分析)
        double periodicity_score = computePeriodicity(occupied_history);
        
        // 综合评分
        double wave_prob = 0.4 * frequency_score + 
                          0.3 * variance_score + 
                          0.3 * periodicity_score;
        
        return std::clamp(wave_prob, 0.0, 1.0);
    }
    
private:
    static double computePeriodicity(const std::deque<double>& history) {
        if (history.size() < 20) return 0.0;
        
        // 简化的周期性检测：检查固定滞后的自相关
        std::vector<int> lags = {5, 10, 15, 20};  // 典型海浪周期对应的帧数
        double max_correlation = 0.0;
        
        for (int lag : lags) {
            if (lag >= static_cast<int>(history.size())) continue;
            
            double correlation = 0.0;
            int count = 0;
            for (size_t i = lag; i < history.size(); ++i) {
                correlation += history[i] * history[i - lag];
                count++;
            }
            correlation /= count;
            max_correlation = std::max(max_correlation, correlation);
        }
        
        return std::min(1.0, max_correlation * 2.0);
    }
};

/**
 * @brief 目标运动学验证器
 * 验证目标轨迹是否符合物理运动规律
 */
class KinematicsValidator {
public:
    /**
     * @brief 验证轨迹连贯性
     * @return 有效轨迹概率 (0-1)
     */
    static double validateTrajectory(const std::deque<Eigen::Vector3d>& trajectory) {
        if (trajectory.size() < 5) return 0.5;
        
        // 1. 检查速度连续性
        std::vector<double> speeds;
        for (size_t i = 1; i < trajectory.size(); ++i) {
            double dist = (trajectory[i] - trajectory[i-1]).head<2>().norm();
            speeds.push_back(dist);  // 假设固定帧率
        }
        
        // 计算速度变化率
        double speed_variation = 0.0;
        for (size_t i = 1; i < speeds.size(); ++i) {
            speed_variation += std::abs(speeds[i] - speeds[i-1]);
        }
        speed_variation /= speeds.size();
        
        // 真实船舶速度变化平稳
        double speed_score = std::exp(-speed_variation * 5.0);
        
        // 2. 检查航向连续性
        std::vector<double> headings;
        for (size_t i = 1; i < trajectory.size(); ++i) {
            Eigen::Vector2d diff = (trajectory[i] - trajectory[i-1]).head<2>();
            if (diff.norm() > 0.1) {
                headings.push_back(std::atan2(diff.y(), diff.x()));
            }
        }
        
        double heading_variation = 0.0;
        for (size_t i = 1; i < headings.size(); ++i) {
            double dh = headings[i] - headings[i-1];
            // 处理角度跳变
            while (dh > M_PI) dh -= 2*M_PI;
            while (dh < -M_PI) dh += 2*M_PI;
            heading_variation += std::abs(dh);
        }
        if (!headings.empty()) {
            heading_variation /= headings.size();
        }
        
        // 真实船舶航向变化平稳
        double heading_score = std::exp(-heading_variation * 3.0);
        
        // 3. 检查轨迹长度
        double total_distance = 0.0;
        for (size_t i = 1; i < trajectory.size(); ++i) {
            total_distance += (trajectory[i] - trajectory[i-1]).head<2>().norm();
        }
        
        // 真实目标应该有一定的移动距离
        double distance_score = std::min(1.0, total_distance / 10.0);
        
        return 0.4 * speed_score + 0.4 * heading_score + 0.2 * distance_score;
    }
    
    /**
     * @brief 预测下一时刻位置
     */
    static Eigen::Vector3d predictPosition(const TrackedTarget& target, double dt) {
        return target.position + target.velocity * dt;
    }
};

/**
 * @brief 动态目标辨识器
 */
class DynamicTargetDiscriminator {
public:
    /**
     * @brief 构造函数
     * @param confirmation_threshold 确认目标所需的连续检测次数
     * @param loss_threshold 丢失目标所需的连续丢失次数
     */
    DynamicTargetDiscriminator(int confirmation_threshold = 5, int loss_threshold = 10,
                               int algorithm_level = 3)
        : confirmation_threshold_(confirmation_threshold),
          loss_threshold_(loss_threshold),
          algorithm_level_(algorithm_level),
          next_id_(0) {}
    
    /**
     * @brief 处理新的栅格地图，更新目标状态
     */
    void processGridMap(const RiskGridMap& grid_map, double current_time) {
        // 1. 提取高占用概率区域作为检测
        std::vector<Eigen::Vector2d> detections;
        for (int r = 0; r < grid_map.rows(); ++r) {
            for (int c = 0; c < grid_map.cols(); ++c) {
                const GridCell& cell = grid_map.getCell(r, c);
                double threshold = 0.5;
                if (algorithm_level_ >= 2) {
                    threshold = 0.4 + 0.2 * cell.bpa.unknown;
                }
                if (algorithm_level_ >= 3) {
                    threshold = std::max(0.35, threshold - 0.1 * cell.temporalStability());
                }
                if (cell.bpa.occupied > threshold) {
                    double x, y;
                    grid_map.gridToWorld(r, c, x, y);
                    detections.emplace_back(x, y);
                    
                    // 更新或创建跟踪目标
                    updateOrCreateTarget(x, y, cell, current_time);
                }
            }
        }
        
        // 2. 更新未匹配到检测的目标
        for (auto& [id, target] : tracked_targets_) {
            bool matched = false;
            for (const auto& det : detections) {
                if ((det - target.position.head<2>()).norm() < 5.0) {
                    matched = true;
                    break;
                }
            }
            
            if (!matched) {
                target.consecutive_misses++;
                target.consecutive_detections = 0;
                
                if (target.consecutive_misses >= loss_threshold_) {
                    target.status = TargetStatus::LOST;
                }
            }
        }
        
        // 3. 清理丢失目标
        cleanupLostTargets();
        
        last_update_time_ = current_time;
    }
    
    /**
     * @brief 获取所有确认的目标
     */
    std::vector<TrackedTarget> getConfirmedTargets() const {
        std::vector<TrackedTarget> result;
        for (const auto& [id, target] : tracked_targets_) {
            if (target.status == TargetStatus::CONFIRMED) {
                result.push_back(target);
            }
        }
        return result;
    }
    
    /**
     * @brief 获取所有跟踪目标
     */
    const std::map<int, TrackedTarget>& getAllTargets() const {
        return tracked_targets_;
    }
    
private:
    void updateOrCreateTarget(double x, double y, const GridCell& cell, double time) {
        (void)time;
        Eigen::Vector3d pos(x, y, 0.0);
        
        // 查找最近的已有目标
        int best_match = -1;
        double min_dist = 10.0;  // 最大关联距离
        if (algorithm_level_ >= 2) {
            min_dist = 8.0;
        }
        if (algorithm_level_ >= 3) {
            min_dist = 6.0;
        }
        
        for (auto& [id, target] : tracked_targets_) {
            double dist = (pos.head<2>() - target.position.head<2>()).norm();
            if (dist < min_dist) {
                min_dist = dist;
                best_match = id;
            }
        }
        
        if (best_match >= 0) {
            // 更新已有目标
            TrackedTarget& target = tracked_targets_[best_match];
            target.updatePosition(pos);
            target.addOccupiedSample(cell.bpa.occupied);
            target.consecutive_detections++;
            target.consecutive_misses = 0;
            
            // 计算稳定性分数
            target.stability_score = cell.temporalStability();
            
            // 分析是否为海浪
            double wave_prob = WaveAnalyzer::analyzeWaveProbability(target.occupied_history);
            double trajectory_score = KinematicsValidator::validateTrajectory(target.trajectory);
            
            // 综合判断目标状态
            double base_conf = (1.0 - wave_prob) * 0.5 + trajectory_score * 0.3 +
                               target.stability_score * 0.2;
            if (algorithm_level_ >= 2) {
                base_conf *= (1.0 - cell.bpa.unknown * 0.4);
            }
            if (algorithm_level_ >= 3) {
                target.confidence = 0.7 * target.confidence + 0.3 * base_conf;
            } else {
                target.confidence = base_conf;
            }

            double wave_threshold = (algorithm_level_ >= 3) ? 0.65 : 0.7;
            if (wave_prob > wave_threshold) {
                target.status = TargetStatus::WAVE;
            } else if (target.consecutive_detections >= confirmation_threshold_ && 
                      target.confidence > 0.6) {
                target.status = TargetStatus::CONFIRMED;
            } else {
                target.status = TargetStatus::CANDIDATE;
            }
        } else {
            // 创建新目标
            TrackedTarget new_target;
            new_target.id = next_id_++;
            new_target.updatePosition(pos);
            new_target.addOccupiedSample(cell.bpa.occupied);
            new_target.consecutive_detections = 1;
            new_target.status = TargetStatus::CANDIDATE;
            tracked_targets_[new_target.id] = new_target;
        }
    }
    
    void cleanupLostTargets() {
        for (auto it = tracked_targets_.begin(); it != tracked_targets_.end(); ) {
            if (it->second.status == TargetStatus::LOST) {
                it = tracked_targets_.erase(it);
            } else {
                ++it;
            }
        }
    }
    
    int confirmation_threshold_;
    int loss_threshold_;
    int algorithm_level_;
    int next_id_;
    double last_update_time_ = 0.0;
    std::map<int, TrackedTarget> tracked_targets_;
};

}  // namespace mass_perception

#endif  // MASS_PERCEPTION_TARGET_DISCRIMINATOR_HPP_
