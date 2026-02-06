/**
 * @file data_compression.hpp
 * @brief Communication-Constrained Data Compression
 * 
 * 通信受限环境下的关键信息提取与数据压缩
 * 基于证据熵的信息价值度量方法
 * 
 * @author Song Zihao
 * @date 2025-01
 */

#ifndef MASS_PERCEPTION_DATA_COMPRESSION_HPP_
#define MASS_PERCEPTION_DATA_COMPRESSION_HPP_

#include <vector>
#include <algorithm>
#include <cmath>
#include <bitset>
#include <cstring>
#include <map>
#include <set>
#include "mass_perception/evidence_theory.hpp"
#include "mass_perception/grid_map.hpp"
#include "mass_perception/target_discriminator.hpp"

namespace mass_perception {

/**
 * @brief 压缩后的栅格单元
 */
struct CompressedCell {
    uint16_t row;
    uint16_t col;
    uint8_t occupied;   // 0-255 量化
    uint8_t unknown;    // 0-255 量化
    uint8_t risk_level; // 0-4
    
    static constexpr size_t BYTES = 7;
    
    void serialize(uint8_t* buffer) const {
        std::memcpy(buffer, &row, 2);
        std::memcpy(buffer + 2, &col, 2);
        buffer[4] = occupied;
        buffer[5] = unknown;
        buffer[6] = risk_level;
    }
    
    void deserialize(const uint8_t* buffer) {
        std::memcpy(&row, buffer, 2);
        std::memcpy(&col, buffer + 2, 2);
        occupied = buffer[4];
        unknown = buffer[5];
        risk_level = buffer[6];
    }
};

/**
 * @brief 压缩后的目标信息
 */
struct CompressedTarget {
    uint8_t id;
    int16_t x;          // 位置 * 10 (0.1m精度)
    int16_t y;
    int16_t vx;         // 速度 * 100 (0.01m/s精度)
    int16_t vy;
    uint8_t confidence; // 0-255
    uint8_t status;     // TargetStatus枚举
    
    static constexpr size_t BYTES = 12;
    
    void serialize(uint8_t* buffer) const {
        buffer[0] = id;
        std::memcpy(buffer + 1, &x, 2);
        std::memcpy(buffer + 3, &y, 2);
        std::memcpy(buffer + 5, &vx, 2);
        std::memcpy(buffer + 7, &vy, 2);
        buffer[9] = confidence;
        buffer[10] = status;
        buffer[11] = 0;  // padding
    }
    
    void deserialize(const uint8_t* buffer) {
        id = buffer[0];
        std::memcpy(&x, buffer + 1, 2);
        std::memcpy(&y, buffer + 3, 2);
        std::memcpy(&vx, buffer + 5, 2);
        std::memcpy(&vy, buffer + 7, 2);
        confidence = buffer[9];
        status = buffer[10];
    }
};

/**
 * @brief 信息价值评估器
 * 基于证据熵和任务相关度评估信息价值
 */
class InformationValueAssessor {
public:
    /**
     * @brief 计算栅格单元的信息价值
     * 
     * 高价值信息：
     * 1. 高风险区域 (高occupied)
     * 2. 高不确定性区域 (高unknown) - 感知盲区
     * 3. 状态变化大的区域
     * 
     * @param cell 栅格单元
     * @return 信息价值 (0-1)
     */
    static double computeCellValue(const GridCell& cell) {
        // 1. 风险价值 - 高风险需要优先传输
        double risk_value = cell.bpa.occupied;
        
        // 2. 不确定性价值 - 高不确定性代表感知盲区，需要关注
        double uncertainty_value = cell.bpa.unknown;
        
        // 3. 变化价值 - 状态快速变化的区域需要频繁更新
        double change_value = computeChangeRate(cell.history);
        
        // 4. 证据熵价值
        double entropy_value = cell.bpa.entropy() / std::log2(3.0);  // 归一化
        
        // 综合信息价值
        return 0.4 * risk_value + 0.25 * uncertainty_value + 
               0.2 * change_value + 0.15 * entropy_value;
    }
    
    /**
     * @brief 计算目标的信息价值
     */
    static double computeTargetValue(const TrackedTarget& target) {
        double value = 0.0;
        
        // 确认目标高价值
        if (target.status == TargetStatus::CONFIRMED) {
            value = 1.0;
        } else if (target.status == TargetStatus::CANDIDATE) {
            value = target.confidence;
        } else {
            value = 0.2;
        }
        
        // 高速目标更重要
        double speed = target.velocity.head<2>().norm();
        value *= (1.0 + std::min(1.0, speed / 10.0) * 0.3);
        
        return std::min(1.0, value);
    }
    
private:
    static double computeChangeRate(const std::vector<BPA>& history) {
        if (history.size() < 2) return 0.0;
        
        double total_change = 0.0;
        for (size_t i = 1; i < history.size(); ++i) {
            total_change += std::abs(history[i].occupied - history[i-1].occupied);
        }
        return std::min(1.0, total_change / history.size() * 5.0);
    }
};

/**
 * @brief 数据压缩器
 */
class DataCompressor {
public:
    /**
     * @brief 构造函数
     * @param max_cells 最大传输栅格数
     * @param max_targets 最大传输目标数
     * @param value_threshold 信息价值阈值
     */
    DataCompressor(int max_cells = 100, int max_targets = 20, double value_threshold = 0.3)
        : max_cells_(max_cells), max_targets_(max_targets), 
          value_threshold_(value_threshold) {}
    
    /**
     * @brief 压缩栅格地图
     * 只保留高价值栅格
     * 
     * @param grid_map 原始栅格地图
     * @return 压缩后的栅格列表
     */
    std::vector<CompressedCell> compressGridMap(const RiskGridMap& grid_map) {
        return compressGridMap(grid_map, 1, 0);
    }

    /**
     * @brief 压缩栅格地图（算法迭代版本 1-3）
     */
    std::vector<CompressedCell> compressGridMap(const RiskGridMap& grid_map,
                                                int level,
                                                size_t budget_bytes,
                                                double value_threshold_override = -1.0) {
        double threshold = (value_threshold_override >= 0.0) ? value_threshold_override : value_threshold_;
        auto valued_cells = collectValuedCells(grid_map, threshold);
        if (valued_cells.empty()) return {};

        int max_cells = max_cells_;
        if (budget_bytes > 0) {
            size_t budget_cells = budget_bytes / CompressedCell::BYTES;
            if (budget_cells > 0) {
                max_cells = std::min<int>(max_cells_, static_cast<int>(budget_cells));
            } else {
                max_cells = 0;
            }
        }
        if (max_cells <= 0) return {};

        std::sort(valued_cells.begin(), valued_cells.end(),
                  std::greater<std::pair<double, std::pair<int, int>>>());

        std::vector<std::pair<double, std::pair<int, int>>> selected;
        selected.reserve(max_cells);

        if (level >= 3) {
            // 强制包含高风险/高不确定区域
            for (const auto& item : valued_cells) {
                if (static_cast<int>(selected.size()) >= max_cells) break;
                int r = item.second.first;
                int c = item.second.second;
                const GridCell& cell = grid_map.getCell(r, c);
                if (cell.getRiskLevel() >= 3 || cell.bpa.unknown > 0.8) {
                    selected.push_back(item);
                }
            }
        }

        if (level >= 2) {
            // 象限均衡采样
            int rows = grid_map.rows();
            int cols = grid_map.cols();
            int mid_r = rows / 2;
            int mid_c = cols / 2;

            std::vector<std::pair<double, std::pair<int, int>>> quad[4];
            for (const auto& item : valued_cells) {
                int r = item.second.first;
                int c = item.second.second;
                int q = (r >= mid_r ? 2 : 0) + (c >= mid_c ? 1 : 0);
                quad[q].push_back(item);
            }

            for (int i = 0; i < 4; ++i) {
                std::sort(quad[i].begin(), quad[i].end(),
                          std::greater<std::pair<double, std::pair<int, int>>>());
            }

            int per_quad = std::max(1, max_cells / 4);
            for (int i = 0; i < 4 && static_cast<int>(selected.size()) < max_cells; ++i) {
                for (int j = 0; j < per_quad && j < static_cast<int>(quad[i].size()); ++j) {
                    selected.push_back(quad[i][j]);
                    if (static_cast<int>(selected.size()) >= max_cells) break;
                }
            }
        }

        // 填充剩余（去重）
        std::set<int> used;
        for (const auto& item : selected) {
            used.insert(item.second.first * grid_map.cols() + item.second.second);
        }
        for (const auto& item : valued_cells) {
            if (static_cast<int>(selected.size()) >= max_cells) break;
            int idx = item.second.first * grid_map.cols() + item.second.second;
            if (used.find(idx) != used.end()) continue;
            selected.push_back(item);
            used.insert(idx);
        }

        std::vector<CompressedCell> result;
        for (const auto& item : selected) {
            int r = item.second.first;
            int c = item.second.second;
            const GridCell& cell = grid_map.getCell(r, c);

            CompressedCell cc;
            cc.row = static_cast<uint16_t>(r);
            cc.col = static_cast<uint16_t>(c);
            cc.occupied = static_cast<uint8_t>(cell.bpa.occupied * 255);
            cc.unknown = static_cast<uint8_t>(cell.bpa.unknown * 255);
            cc.risk_level = static_cast<uint8_t>(cell.getRiskLevel());
            result.push_back(cc);
        }

        return result;
    }
    
    /**
     * @brief 压缩目标列表
     */
    std::vector<CompressedTarget> compressTargets(
        const std::vector<TrackedTarget>& targets) {
        return compressTargets(targets, 1);
    }

    /**
     * @brief 压缩目标列表（算法迭代版本 1-3）
     */
    std::vector<CompressedTarget> compressTargets(
        const std::vector<TrackedTarget>& targets, int level) {
        std::vector<std::pair<double, const TrackedTarget*>> valued_targets;
        for (const auto& target : targets) {
            double value = InformationValueAssessor::computeTargetValue(target);
            if (level >= 3) {
                double speed = target.velocity.head<2>().norm();
                value *= (1.0 + std::min(1.0, speed / 5.0) * 0.3);
            }
            valued_targets.push_back({value, &target});
        }

        std::sort(valued_targets.begin(), valued_targets.end(),
                  [](const auto& a, const auto& b) { return a.first > b.first; });

        std::vector<CompressedTarget> result;
        int count = std::min(static_cast<int>(valued_targets.size()), max_targets_);

        for (int i = 0; i < count; ++i) {
            const TrackedTarget* t = valued_targets[i].second;
            if (level >= 2 && t->status == TargetStatus::WAVE) {
                continue;
            }

            CompressedTarget ct;
            ct.id = static_cast<uint8_t>(t->id % 256);
            ct.x = static_cast<int16_t>(t->position.x() * 10);
            ct.y = static_cast<int16_t>(t->position.y() * 10);
            ct.vx = static_cast<int16_t>(t->velocity.x() * 100);
            ct.vy = static_cast<int16_t>(t->velocity.y() * 100);
            ct.confidence = static_cast<uint8_t>(t->confidence * 255);
            ct.status = static_cast<uint8_t>(t->status);
            result.push_back(ct);
        }

        return result;
    }
    
    /**
     * @brief 计算压缩率
     */
    static double computeCompressionRatio(
        const RiskGridMap& original,
        const std::vector<CompressedCell>& compressed) {
        
        // 原始数据大小（假设每个cell 32字节）
        size_t original_size = original.rows() * original.cols() * 32;
        size_t compressed_size = compressed.size() * CompressedCell::BYTES;
        
        return 1.0 - static_cast<double>(compressed_size) / original_size;
    }
    
    /**
     * @brief 序列化压缩数据为字节流
     */
    static std::vector<uint8_t> serialize(
        const std::vector<CompressedCell>& cells,
        const std::vector<CompressedTarget>& targets) {
        
        // 头部: cell数量(2字节) + target数量(1字节)
        size_t total_size = 3 + cells.size() * CompressedCell::BYTES +
                           targets.size() * CompressedTarget::BYTES;
        
        std::vector<uint8_t> buffer(total_size);
        size_t offset = 0;
        
        // 写入数量
        uint16_t num_cells = static_cast<uint16_t>(cells.size());
        uint8_t num_targets = static_cast<uint8_t>(targets.size());
        std::memcpy(buffer.data() + offset, &num_cells, 2);
        offset += 2;
        buffer[offset++] = num_targets;
        
        // 写入cells
        for (const auto& cell : cells) {
            cell.serialize(buffer.data() + offset);
            offset += CompressedCell::BYTES;
        }
        
        // 写入targets
        for (const auto& target : targets) {
            target.serialize(buffer.data() + offset);
            offset += CompressedTarget::BYTES;
        }
        
        return buffer;
    }

private:
    std::vector<std::pair<double, std::pair<int, int>>> collectValuedCells(
        const RiskGridMap& grid_map, double threshold) {
        std::vector<std::pair<double, std::pair<int, int>>> valued_cells;
        for (int r = 0; r < grid_map.rows(); ++r) {
            for (int c = 0; c < grid_map.cols(); ++c) {
                const GridCell& cell = grid_map.getCell(r, c);
                double value = InformationValueAssessor::computeCellValue(cell);
                if (value >= threshold) {
                    valued_cells.push_back({value, {r, c}});
                }
            }
        }
        return valued_cells;
    }

    int max_cells_;
    int max_targets_;
    double value_threshold_;
};

/**
 * @brief 增量更新压缩器
 * 只传输与上次不同的数据
 */
class IncrementalCompressor {
public:
    /**
     * @brief 计算增量更新
     */
    std::vector<CompressedCell> computeDelta(
        const std::vector<CompressedCell>& current,
        double change_threshold = 0.1) {
        
        std::vector<CompressedCell> delta;
        
        for (const auto& cell : current) {
            auto it = last_state_.find({cell.row, cell.col});
            
            if (it == last_state_.end()) {
                // 新栅格
                delta.push_back(cell);
            } else {
                // 检查是否变化显著
                double occ_change = std::abs(
                    static_cast<double>(cell.occupied - it->second.occupied) / 255.0);
                
                if (occ_change > change_threshold || 
                    cell.risk_level != it->second.risk_level) {
                    delta.push_back(cell);
                }
            }
        }
        
        // 更新状态
        last_state_.clear();
        for (const auto& cell : current) {
            last_state_[{cell.row, cell.col}] = cell;
        }
        
        return delta;
    }
    
private:
    std::map<std::pair<uint16_t, uint16_t>, CompressedCell> last_state_;
};

}  // namespace mass_perception

#endif  // MASS_PERCEPTION_DATA_COMPRESSION_HPP_
