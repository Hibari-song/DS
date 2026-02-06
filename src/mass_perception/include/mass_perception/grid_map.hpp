/**
 * @file grid_map.hpp
 * @brief Environment Risk Grid Map System
 * 
 * 海上环境风险栅格地图系统
 * 用于表示目标存在/不存在/不确定三种状态的空间分布
 * 
 * @author Song Zihao
 * @date 2025-01
 */

#ifndef MASS_PERCEPTION_GRID_MAP_HPP_
#define MASS_PERCEPTION_GRID_MAP_HPP_

#include <vector>
#include <memory>
#include <mutex>
#include <chrono>
#include <algorithm>
#include <Eigen/Dense>
#include "mass_perception/evidence_theory.hpp"

namespace mass_perception {

/**
 * @brief 栅格单元
 */
struct GridCell {
    BPA bpa;                          // 基本概率分配
    double last_update_time;          // 最后更新时间
    int update_count;                 // 更新次数
    std::vector<BPA> history;         // 历史BPA记录(用于时序分析)
    static constexpr int MAX_HISTORY = 30;  // 保存最近30帧
    
    GridCell() : last_update_time(0.0), update_count(0) {}
    
    /**
     * @brief 更新栅格单元
     */
    void update(const BPA& new_bpa, double current_time) {
        // 时间衰减旧证据
        double dt = current_time - last_update_time;
        if (dt > 0.1 && last_update_time > 0) {
            bpa = EvidenceDecay::temporalDecay(bpa, dt, 0.5);
        }
        
        // 证据融合
        bpa = DempsterShafer::combine(bpa, new_bpa);
        
        // 更新历史记录
        history.push_back(bpa);
        if (history.size() > MAX_HISTORY) {
            history.erase(history.begin());
        }
        
        last_update_time = current_time;
        update_count++;
    }
    
    /**
     * @brief 获取风险等级 (用于可视化)
     * @return 0=安全(绿色), 1=低风险(黄色), 2=中风险(橙色), 3=高风险(红色), 4=未知(灰色)
     */
    int getRiskLevel() const {
        if (bpa.unknown > 0.7) return 4;        // 高不确定性 - 灰色
        if (bpa.occupied > 0.8) return 3;       // 高风险 - 红色
        if (bpa.occupied > 0.5) return 2;       // 中风险 - 橙色
        if (bpa.occupied > 0.2) return 1;       // 低风险 - 黄色
        return 0;                               // 安全 - 绿色
    }
    
    /**
     * @brief 分析时序稳定性
     * 判断该栅格是否为稳定目标（非海浪干扰）
     */
    double temporalStability() const {
        if (history.size() < 5) return 0.5;  // 数据不足，返回中等稳定性
        
        // 计算占用概率的标准差
        double sum = 0.0, sum_sq = 0.0;
        for (const auto& h : history) {
            sum += h.occupied;
            sum_sq += h.occupied * h.occupied;
        }
        double mean = sum / history.size();
        double variance = sum_sq / history.size() - mean * mean;
        double std_dev = std::sqrt(std::max(0.0, variance));
        
        // 低标准差 = 高稳定性
        return 1.0 - std::min(1.0, std_dev * 3.0);
    }
};

/**
 * @brief 环境风险栅格地图
 */
class RiskGridMap {
public:
    /**
     * @brief 构造函数
     * @param width 地图宽度(米)
     * @param height 地图高度(米)
     * @param resolution 分辨率(米/栅格)
     * @param origin_x 原点X坐标
     * @param origin_y 原点Y坐标
     */
    RiskGridMap(double width, double height, double resolution,
                double origin_x = 0.0, double origin_y = 0.0)
        : width_(width), height_(height), resolution_(resolution),
          origin_x_(origin_x), origin_y_(origin_y) {
        
        cols_ = static_cast<int>(width / resolution);
        rows_ = static_cast<int>(height / resolution);
        cells_.resize(rows_ * cols_);
    }
    
    /**
     * @brief 世界坐标转栅格索引
     */
    bool worldToGrid(double x, double y, int& row, int& col) const {
        col = static_cast<int>((x - origin_x_) / resolution_);
        row = static_cast<int>((y - origin_y_) / resolution_);
        return isValid(row, col);
    }
    
    /**
     * @brief 栅格索引转世界坐标
     */
    void gridToWorld(int row, int col, double& x, double& y) const {
        x = origin_x_ + (col + 0.5) * resolution_;
        y = origin_y_ + (row + 0.5) * resolution_;
    }
    
    /**
     * @brief 检查索引有效性
     */
    bool isValid(int row, int col) const {
        return row >= 0 && row < rows_ && col >= 0 && col < cols_;
    }
    
    /**
     * @brief 获取栅格单元
     */
    GridCell& getCell(int row, int col) {
        return cells_[row * cols_ + col];
    }
    
    const GridCell& getCell(int row, int col) const {
        return cells_[row * cols_ + col];
    }
    
    /**
     * @brief 通过世界坐标更新栅格
     */
    void updateCell(double x, double y, const BPA& bpa, double time) {
        int row, col;
        if (worldToGrid(x, y, row, col)) {
            std::lock_guard<std::mutex> lock(mutex_);
            cells_[row * cols_ + col].update(bpa, time);
        }
    }
    
    /**
     * @brief 更新射线路径上的栅格 (用于处理传感器观测)
     * 从传感器位置到目标位置，中间路径标记为free
     */
    void updateRay(double sensor_x, double sensor_y, 
                   double target_x, double target_y,
                   const BPA& target_bpa, double time) {
        BPA free_bpa(0.0, 0.8, 0.2);
        updateRay(sensor_x, sensor_y, target_x, target_y, target_bpa, time, free_bpa);
    }

    /**
     * @brief 更新射线路径上的栅格 (自定义free概率)
     */
    void updateRay(double sensor_x, double sensor_y,
                   double target_x, double target_y,
                   const BPA& target_bpa, double time,
                   const BPA& free_bpa) {
        // Bresenham射线算法
        int x0, y0, x1, y1;
        worldToGrid(sensor_x, sensor_y, y0, x0);
        worldToGrid(target_x, target_y, y1, x1);

        // Clamp to map bounds to avoid extremely long rays when points fall outside
        x0 = std::clamp(x0, 0, cols_ - 1);
        y0 = std::clamp(y0, 0, rows_ - 1);
        x1 = std::clamp(x1, 0, cols_ - 1);
        y1 = std::clamp(y1, 0, rows_ - 1);
        
        int dx = std::abs(x1 - x0);
        int dy = std::abs(y1 - y0);
        int sx = x0 < x1 ? 1 : -1;
        int sy = y0 < y1 ? 1 : -1;
        int err = dx - dy;
        
        std::lock_guard<std::mutex> lock(mutex_);
        while (true) {
            if (isValid(y0, x0)) {
                if (x0 == x1 && y0 == y1) {
                    // 目标位置
                    cells_[y0 * cols_ + x0].update(target_bpa, time);
                } else {
                    // 中间路径
                    cells_[y0 * cols_ + x0].update(free_bpa, time);
                }
            }
            
            if (x0 == x1 && y0 == y1) break;
            
            int e2 = 2 * err;
            if (e2 > -dy) { err -= dy; x0 += sx; }
            if (e2 < dx) { err += dx; y0 += sy; }
        }
    }
    
    /**
     * @brief 全局时间衰减更新
     */
    void applyGlobalDecay(double current_time, double decay_rate = 0.1) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& cell : cells_) {
            double dt = current_time - cell.last_update_time;
            if (dt > 0.5) {  // 超过0.5秒未更新的栅格进行衰减
                cell.bpa = EvidenceDecay::temporalDecay(cell.bpa, dt, decay_rate);
            }
        }
    }
    
    /**
     * @brief 获取高风险区域
     * @return 高风险栅格的世界坐标列表
     */
    std::vector<Eigen::Vector2d> getHighRiskCells(double threshold = 0.7) const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<Eigen::Vector2d> result;
        for (int r = 0; r < rows_; ++r) {
            for (int c = 0; c < cols_; ++c) {
                if (cells_[r * cols_ + c].bpa.occupied >= threshold) {
                    double x, y;
                    gridToWorld(r, c, x, y);
                    result.emplace_back(x, y);
                }
            }
        }
        return result;
    }
    
    /**
     * @brief 获取高不确定性区域(感知盲区)
     */
    std::vector<Eigen::Vector2d> getUncertainCells(double threshold = 0.7) const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<Eigen::Vector2d> result;
        for (int r = 0; r < rows_; ++r) {
            for (int c = 0; c < cols_; ++c) {
                if (cells_[r * cols_ + c].bpa.unknown >= threshold) {
                    double x, y;
                    gridToWorld(r, c, x, y);
                    result.emplace_back(x, y);
                }
            }
        }
        return result;
    }
    
    // Getters
    int rows() const { return rows_; }
    int cols() const { return cols_; }
    double resolution() const { return resolution_; }
    double width() const { return width_; }
    double height() const { return height_; }
    double originX() const { return origin_x_; }
    double originY() const { return origin_y_; }
    std::unique_lock<std::mutex> acquireLock() const { return std::unique_lock<std::mutex>(mutex_); }

private:
    double width_, height_;
    double resolution_;
    double origin_x_, origin_y_;
    int rows_, cols_;
    std::vector<GridCell> cells_;
    mutable std::mutex mutex_;
};

}  // namespace mass_perception

#endif  // MASS_PERCEPTION_GRID_MAP_HPP_
