/**
 * @file evidence_theory.hpp
 * @brief Dempster-Shafer Evidence Theory Implementation
 * 
 * 基于Dempster-Shafer证据理论的多源数据融合
 * 用于处理传感器感知中的不确定性建模与冲突消解
 * 
 * @author Song Zihao
 * @date 2025-01
 */

#ifndef MASS_PERCEPTION_EVIDENCE_THEORY_HPP_
#define MASS_PERCEPTION_EVIDENCE_THEORY_HPP_

#include <vector>
#include <array>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <Eigen/Dense>

namespace mass_perception {

/**
 * @brief 基本概率分配 (Basic Probability Assignment, BPA)
 * 
 * 栅格单元的三种状态：
 * - OCCUPIED: 目标存在
 * - FREE: 目标不存在  
 * - UNKNOWN: 不确定状态
 */
struct BPA {
    double occupied;   // m({occupied}) - 目标存在概率
    double free;       // m({free}) - 目标不存在概率
    double unknown;    // m({occupied, free}) - 不确定性概率
    
    BPA() : occupied(0.0), free(0.0), unknown(1.0) {}
    BPA(double occ, double fre, double unk) 
        : occupied(occ), free(fre), unknown(unk) {}
    
    /**
     * @brief 归一化BPA确保概率和为1
     */
    void normalize() {
        double sum = occupied + free + unknown;
        if (sum > 0) {
            occupied /= sum;
            free /= sum;
            unknown /= sum;
        }
    }
    
    /**
     * @brief 检查BPA有效性
     */
    bool isValid() const {
        double sum = occupied + free + unknown;
        return std::abs(sum - 1.0) < 1e-6 && 
               occupied >= 0 && free >= 0 && unknown >= 0;
    }
    
    /**
     * @brief 计算信度函数 Bel(A)
     * Bel({occupied}) = m({occupied})
     */
    double beliefOccupied() const { return occupied; }
    double beliefFree() const { return free; }
    
    /**
     * @brief 计算似真度函数 Pl(A)
     * Pl({occupied}) = m({occupied}) + m({occupied, free})
     */
    double plausibilityOccupied() const { return occupied + unknown; }
    double plausibilityFree() const { return free + unknown; }
    
    /**
     * @brief 计算证据熵 (Evidence Entropy)
     * 用于衡量不确定性程度，用于数据压缩时的信息价值度量
     */
    double entropy() const {
        double h = 0.0;
        if (occupied > 1e-10) h -= occupied * std::log2(occupied);
        if (free > 1e-10) h -= free * std::log2(free);
        if (unknown > 1e-10) h -= unknown * std::log2(unknown);
        return h;
    }
    
    /**
     * @brief 计算不确定性度量
     * 综合考虑不确定性分量和概率分布的离散程度
     */
    double uncertainty() const {
        // 不确定性 = unknown分量 + 概率分布熵
        return unknown + entropy() / std::log2(3.0);  // 归一化到[0,2]
    }
};

/**
 * @brief 传感器可信度模型
 */
struct SensorReliability {
    double detection_reliability;   // 检测可信度
    double range_reliability;       // 距离可信度
    double weather_factor;          // 天气影响因子 (0-1, 1为无影响)
    
    SensorReliability() 
        : detection_reliability(0.9), range_reliability(0.95), weather_factor(1.0) {}
    
    double overallReliability() const {
        return detection_reliability * range_reliability * weather_factor;
    }
};

/**
 * @brief Dempster-Shafer证据融合器
 */
class DempsterShafer {
public:
    DempsterShafer() = default;
    
    /**
     * @brief Dempster合成规则 - 融合两个BPA
     * 
     * @param bpa1 第一个BPA
     * @param bpa2 第二个BPA
     * @return 融合后的BPA
     */
    static BPA combine(const BPA& bpa1, const BPA& bpa2) {
        // 计算冲突因子 K
        double k = bpa1.occupied * bpa2.free + bpa1.free * bpa2.occupied;
        
        if (k >= 1.0 - 1e-10) {
            // 完全冲突，返回最大不确定性
            return BPA(0.0, 0.0, 1.0);
        }
        
        double norm = 1.0 / (1.0 - k);
        
        BPA result;
        // m12({occupied})
        result.occupied = norm * (bpa1.occupied * bpa2.occupied + 
                                   bpa1.occupied * bpa2.unknown + 
                                   bpa1.unknown * bpa2.occupied);
        
        // m12({free})
        result.free = norm * (bpa1.free * bpa2.free + 
                              bpa1.free * bpa2.unknown + 
                              bpa1.unknown * bpa2.free);
        
        // m12({occupied, free})
        result.unknown = norm * bpa1.unknown * bpa2.unknown;
        
        result.normalize();
        return result;
    }
    
    /**
     * @brief 融合多个BPA
     * 
     * @param bpas BPA列表
     * @return 融合后的BPA
     */
    static BPA combineMultiple(const std::vector<BPA>& bpas) {
        if (bpas.empty()) {
            return BPA();  // 返回完全不确定
        }
        
        BPA result = bpas[0];
        for (size_t i = 1; i < bpas.size(); ++i) {
            result = combine(result, bpas[i]);
        }
        return result;
    }
    
    /**
     * @brief 加权Dempster融合 - 根据传感器可信度加权
     * 
     * @param bpas BPA列表
     * @param weights 权重列表
     * @return 融合后的BPA
     */
    static BPA combineWeighted(const std::vector<BPA>& bpas, 
                               const std::vector<double>& weights) {
        if (bpas.empty() || bpas.size() != weights.size()) {
            return BPA();
        }
        
        // 根据权重调整BPA (Murphy方法的变体)
        std::vector<BPA> adjusted_bpas;
        double total_weight = 0.0;
        for (double w : weights) total_weight += w;
        
        for (size_t i = 0; i < bpas.size(); ++i) {
            double w = weights[i] / total_weight;
            BPA adj;
            adj.occupied = w * bpas[i].occupied + (1.0 - w) * 0.0;
            adj.free = w * bpas[i].free + (1.0 - w) * 0.0;
            adj.unknown = w * bpas[i].unknown + (1.0 - w) * 1.0;
            adj.normalize();
            adjusted_bpas.push_back(adj);
        }
        
        return combineMultiple(adjusted_bpas);
    }
    
    /**
     * @brief 计算冲突度 K
     * 
     * @param bpa1 第一个BPA
     * @param bpa2 第二个BPA
     * @return 冲突度 [0, 1]
     */
    static double conflictDegree(const BPA& bpa1, const BPA& bpa2) {
        return bpa1.occupied * bpa2.free + bpa1.free * bpa2.occupied;
    }
    
    /**
     * @brief 自适应冲突消解融合
     * 当检测到高冲突时，降低冲突源权重
     * 
     * @param bpas BPA列表
     * @param reliabilities 传感器可信度列表
     * @return 融合后的BPA
     */
    static BPA adaptiveFusion(const std::vector<BPA>& bpas,
                              const std::vector<SensorReliability>& reliabilities) {
        if (bpas.empty()) return BPA();
        if (bpas.size() == 1) return bpas[0];
        
        // 计算每对传感器之间的冲突度
        std::vector<double> avg_conflicts(bpas.size(), 0.0);
        for (size_t i = 0; i < bpas.size(); ++i) {
            for (size_t j = 0; j < bpas.size(); ++j) {
                if (i != j) {
                    avg_conflicts[i] += conflictDegree(bpas[i], bpas[j]);
                }
            }
            avg_conflicts[i] /= (bpas.size() - 1);
        }
        
        // 根据冲突度和可信度计算自适应权重
        std::vector<double> weights(bpas.size());
        for (size_t i = 0; i < bpas.size(); ++i) {
            // 高冲突降权，高可信度加权
            double conflict_factor = 1.0 - avg_conflicts[i];
            double reliability = (i < reliabilities.size()) ? 
                                 reliabilities[i].overallReliability() : 0.8;
            weights[i] = conflict_factor * reliability;
        }
        
        return combineWeighted(bpas, weights);
    }
};

/**
 * @brief 证据衰减模型
 * 用于处理时间维度上的证据更新
 */
class EvidenceDecay {
public:
    /**
     * @brief 时间衰减
     * 随时间推移，证据向不确定性退化
     * 
     * @param bpa 原始BPA
     * @param dt 时间间隔(秒)
     * @param decay_rate 衰减率
     * @return 衰减后的BPA
     */
    static BPA temporalDecay(const BPA& bpa, double dt, double decay_rate = 0.1) {
        double decay = std::exp(-decay_rate * dt);
        
        BPA result;
        result.occupied = bpa.occupied * decay;
        result.free = bpa.free * decay;
        result.unknown = 1.0 - result.occupied - result.free;
        
        return result;
    }
    
    /**
     * @brief 距离衰减
     * 随距离增加，传感器可信度降低
     * 
     * @param bpa 原始BPA
     * @param distance 距离(米)
     * @param max_range 最大有效距离(米)
     * @return 衰减后的BPA
     */
    static BPA distanceDecay(const BPA& bpa, double distance, double max_range = 100.0) {
        if (distance >= max_range) {
            return BPA(0.0, 0.0, 1.0);  // 超出范围，完全不确定
        }
        
        double decay = 1.0 - std::pow(distance / max_range, 2);
        
        BPA result;
        result.occupied = bpa.occupied * decay;
        result.free = bpa.free * decay;
        result.unknown = 1.0 - result.occupied - result.free;
        
        return result;
    }
};

}  // namespace mass_perception

#endif  // MASS_PERCEPTION_EVIDENCE_THEORY_HPP_
