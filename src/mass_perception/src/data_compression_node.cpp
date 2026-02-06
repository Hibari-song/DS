/**
 * @file data_compression_node.cpp
 * @brief Data Compression Node for Communication-Constrained Environments
 * 
 * 通信受限环境下的数据压缩节点
 * 基于证据熵筛选关键信息并压缩传输
 * 
 * @author Song Zihao
 * @date 2025-01
 */

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <std_msgs/msg/byte_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <algorithm>
#include <cmath>

#include "mass_perception/evidence_theory.hpp"
#include "mass_perception/grid_map.hpp"
#include "mass_perception/data_compression.hpp"

using namespace mass_perception;

class DataCompressionNode : public rclcpp::Node {
public:
    DataCompressionNode() : Node("data_compression_node") {
        // 参数
        this->declare_parameter("max_cells", 100);
        this->declare_parameter("max_targets", 20);
        this->declare_parameter("value_threshold", 0.3);
        this->declare_parameter("bandwidth_limit", 10000);  // bytes/s
        this->declare_parameter("update_rate", 2.0);        // Hz
        this->declare_parameter("use_incremental", true);
        this->declare_parameter("compression_level", 3);    // 1-3
        this->declare_parameter("grid_topic", std::string("auto"));
        this->declare_parameter("grid_topic_refined", std::string("/mass/risk_grid_map_local_refined"));
        this->declare_parameter("grid_topic_local", std::string("/mass/risk_grid_map_local"));
        this->declare_parameter("grid_fallback_timeout", 1.0);
        this->declare_parameter("adaptive_value_threshold", true);
        this->declare_parameter("min_value_threshold", 0.15);
        this->declare_parameter("max_value_threshold", 0.65);
        
        int max_cells = this->get_parameter("max_cells").as_int();
        int max_targets = this->get_parameter("max_targets").as_int();
        double value_threshold = this->get_parameter("value_threshold").as_double();
        bandwidth_limit_ = this->get_parameter("bandwidth_limit").as_int();
        double update_rate = this->get_parameter("update_rate").as_double();
        update_rate_ = update_rate;
        use_incremental_ = this->get_parameter("use_incremental").as_bool();
        compression_level_ = this->get_parameter("compression_level").as_int();
        compressor_value_threshold_ = value_threshold;
        grid_topic_mode_ = this->get_parameter("grid_topic").as_string();
        grid_topic_refined_ = this->get_parameter("grid_topic_refined").as_string();
        grid_topic_local_ = this->get_parameter("grid_topic_local").as_string();
        grid_fallback_timeout_ = this->get_parameter("grid_fallback_timeout").as_double();
        adaptive_value_threshold_ = this->get_parameter("adaptive_value_threshold").as_bool();
        min_value_threshold_ = this->get_parameter("min_value_threshold").as_double();
        max_value_threshold_ = this->get_parameter("max_value_threshold").as_double();
        
        // 初始化压缩器
        compressor_ = std::make_unique<DataCompressor>(max_cells, max_targets, value_threshold);
        incremental_compressor_ = std::make_unique<IncrementalCompressor>();
        
        // 初始化内部栅格地图 (将根据输入动态调整)
        grid_map_ = std::make_unique<RiskGridMap>(200.0, 200.0, 1.0, -100.0, -100.0);
        
        // 订阅
        if (grid_topic_mode_.empty() || grid_topic_mode_ == "auto") {
            grid_refined_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
                grid_topic_refined_, 10,
                std::bind(&DataCompressionNode::gridRefinedCallback, this, std::placeholders::_1));
            grid_local_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
                grid_topic_local_, 10,
                std::bind(&DataCompressionNode::gridLocalCallback, this, std::placeholders::_1));
        } else {
            grid_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
                grid_topic_mode_, 10,
                std::bind(&DataCompressionNode::gridCallback, this, std::placeholders::_1));
        }
        
        targets_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
            "/mass/confirmed_targets", 10,
            std::bind(&DataCompressionNode::targetsCallback, this, std::placeholders::_1));
        
        // 发布压缩数据
        compressed_pub_ = this->create_publisher<std_msgs::msg::ByteMultiArray>(
            "/mass/compressed_data", 10);
        
        // 发布统计
        stats_pub_ = this->create_publisher<std_msgs::msg::String>(
            "/mass/compression_stats", 10);
        
        // 定时器
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate)),
            std::bind(&DataCompressionNode::timerCallback, this));
        
        RCLCPP_INFO(this->get_logger(), 
            "Data Compression Node started. Max cells: %d, Bandwidth: %d B/s, Level: %d",
            max_cells, bandwidth_limit_, compression_level_);
    }

private:
    void gridCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        handleGrid(msg, "single");
    }

    void gridRefinedCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        last_refined_time_ = this->now().seconds();
        handleGrid(msg, "refined");
    }

    void gridLocalCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        double now_time = this->now().seconds();
        if (last_refined_time_ > 0.0 &&
            grid_fallback_timeout_ > 0.0 &&
            (now_time - last_refined_time_) < grid_fallback_timeout_) {
            return;
        }
        handleGrid(msg, "local");
    }

    void handleGrid(const nav_msgs::msg::OccupancyGrid::SharedPtr msg, const std::string& source) {
        std::lock_guard<std::mutex> lock(mutex_);
        ensureGridMap(*msg);
        
        // 更新内部栅格地图
        double current_time = this->now().seconds();
        
        size_t high_count = 0;
        size_t unknown_count = 0;
        for (size_t i = 0; i < msg->data.size(); ++i) {
            int r = i / msg->info.width;
            int c = i % msg->info.width;
            
            if (r < grid_map_->rows() && c < grid_map_->cols()) {
                GridCell& cell = grid_map_->getCell(r, c);
                
                int8_t value = msg->data[i];
                if (value == -1) {
                    cell.bpa = BPA(0.0, 0.0, 1.0);
                    unknown_count++;
                } else {
                    double occupied = std::clamp(static_cast<double>(value) / 100.0, 0.0, 1.0);
                    double confidence = std::abs(occupied - 0.5) * 2.0;
                    double unknown = 0.05 + (1.0 - confidence) * 0.25;
                    double free = 1.0 - occupied - unknown;
                    if (free < 0.0) {
                        unknown = std::max(0.0, unknown + free);
                        free = 0.0;
                    }
                    cell.bpa = BPA(occupied, free, unknown);
                    cell.bpa.normalize();
                    if (occupied >= 0.7) {
                        high_count++;
                    }
                }
                cell.last_update_time = current_time;
                cell.update_count += 1;
                cell.history.push_back(cell.bpa);
                if (cell.history.size() > GridCell::MAX_HISTORY) {
                    cell.history.erase(cell.history.begin());
                }
            }
        }
        
        grid_received_ = true;
        last_grid_source_ = source;
        last_input_cells_ = msg->data.size();
        last_high_count_ = high_count;
        last_unknown_count_ = unknown_count;
    }

    void ensureGridMap(const nav_msgs::msg::OccupancyGrid& msg) {
        int rows = static_cast<int>(msg.info.height);
        int cols = static_cast<int>(msg.info.width);
        if (rows <= 0 || cols <= 0) {
            return;
        }
        double res = msg.info.resolution;
        double width_m = cols * res;
        double height_m = rows * res;
        double origin_x = msg.info.origin.position.x;
        double origin_y = msg.info.origin.position.y;

        bool need_reset = !grid_map_;
        if (!need_reset) {
            need_reset = (grid_map_->rows() != rows) ||
                         (grid_map_->cols() != cols) ||
                         (std::abs(grid_map_->resolution() - res) > 1e-6) ||
                         (std::abs(grid_map_->originX() - origin_x) > 1e-3) ||
                         (std::abs(grid_map_->originY() - origin_y) > 1e-3);
        }
        if (need_reset) {
            grid_map_ = std::make_unique<RiskGridMap>(width_m, height_m, res, origin_x, origin_y);
        }
    }
    
    void targetsCallback(const geometry_msgs::msg::PoseArray::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        current_targets_.clear();
        for (const auto& pose : msg->poses) {
            TrackedTarget target;
            target.position = Eigen::Vector3d(
                pose.position.x, pose.position.y, pose.position.z);
            target.status = TargetStatus::CONFIRMED;
            target.confidence = 0.9;
            current_targets_.push_back(target);
        }
    }
    
    void timerCallback() {
        if (!grid_received_) return;
        
        std::lock_guard<std::mutex> lock(mutex_);
        
        // 压缩栅格地图
        // 计算带宽预算
        double update_interval = 0.5;  // 2Hz
        if (update_rate_ > 0.1) {
            update_interval = 1.0 / update_rate_;
        }
        size_t budget_bytes = static_cast<size_t>(bandwidth_limit_ * update_interval);

        // 压缩目标
        auto compressed_targets = compressor_->compressTargets(current_targets_, compression_level_);
        size_t target_bytes = compressed_targets.size() * CompressedTarget::BYTES;

        // 计算自适应信息阈值
        double density = 0.0;
        if (last_input_cells_ > 0) {
            density = static_cast<double>(last_high_count_ + last_unknown_count_) /
                      static_cast<double>(last_input_cells_);
        }
        double threshold = compressor_value_threshold_;
        if (adaptive_value_threshold_) {
            double norm = std::clamp(density / 0.3, 0.0, 1.0);
            double adaptive = max_value_threshold_ - norm * (max_value_threshold_ - min_value_threshold_);
            threshold = 0.5 * adaptive + 0.5 * compressor_value_threshold_;
        }

        // 压缩栅格地图（剩余预算）
        size_t budget_cells_bytes = budget_bytes > target_bytes ? budget_bytes - target_bytes : 0;
        auto compressed_cells = compressor_->compressGridMap(*grid_map_, compression_level_, budget_cells_bytes, threshold);
        
        // 增量压缩
        if (use_incremental_) {
            compressed_cells = incremental_compressor_->computeDelta(compressed_cells, 0.1);
        }
        
        // 序列化
        auto serialized = DataCompressor::serialize(compressed_cells, compressed_targets);
        
        // 检查带宽限制
        size_t max_bytes = budget_bytes;
        if (serialized.size() > max_bytes) {
            // 需要进一步压缩或丢弃部分数据
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "Data exceeds bandwidth limit: %zu > %zu bytes", 
                serialized.size(), max_bytes);
        }
        
        // 发布压缩数据
        auto msg = std::make_unique<std_msgs::msg::ByteMultiArray>();
        msg->data.resize(serialized.size());
        std::copy(serialized.begin(), serialized.end(), msg->data.begin());
        compressed_pub_->publish(std::move(msg));
        
        // 更新统计
        total_original_bytes_ += grid_map_->rows() * grid_map_->cols() * 32 + 
                                 current_targets_.size() * 64;
        total_compressed_bytes_ += serialized.size();
        
        publishStats(compressed_cells.size(), compressed_targets.size(), serialized.size(), budget_bytes, density, threshold);
    }
    
    void publishStats(size_t num_cells, size_t num_targets, size_t bytes, size_t budget_bytes,
                      double density, double threshold) {
        double compression_ratio = 0.0;
        if (total_original_bytes_ > 0) {
            compression_ratio = 1.0 - static_cast<double>(total_compressed_bytes_) / 
                                      total_original_bytes_;
        }
        
        char buffer[256];
        snprintf(buffer, sizeof(buffer),
            "Compression(L%d): Src=%s Cells=%zu/%zu Targets=%zu Bytes=%zu Budget=%zu Thr=%.2f Density=%.3f Ratio=%.1f%%, "
            "Total: %.1f KB -> %.1f KB",
            compression_level_, last_grid_source_.c_str(), num_cells, last_input_cells_, num_targets,
            bytes, budget_bytes, threshold, density, compression_ratio * 100,
            total_original_bytes_ / 1024.0, total_compressed_bytes_ / 1024.0);
        
        auto msg = std::make_unique<std_msgs::msg::String>();
        msg->data = buffer;
        stats_pub_->publish(std::move(msg));
    }
    
    std::unique_ptr<DataCompressor> compressor_;
    std::unique_ptr<IncrementalCompressor> incremental_compressor_;
    std::unique_ptr<RiskGridMap> grid_map_;
    std::vector<TrackedTarget> current_targets_;
    std::mutex mutex_;
    
    int bandwidth_limit_;
    bool use_incremental_;
    int compression_level_ = 3;
    double update_rate_ = 2.0;
    bool grid_received_ = false;
    bool adaptive_value_threshold_ = true;
    double min_value_threshold_ = 0.15;
    double max_value_threshold_ = 0.65;
    double compressor_value_threshold_ = 0.3;
    std::string grid_topic_mode_;
    std::string grid_topic_refined_;
    std::string grid_topic_local_;
    double grid_fallback_timeout_ = 1.0;
    double last_refined_time_ = -1.0;
    std::string last_grid_source_ = "auto";
    size_t last_input_cells_ = 0;
    size_t last_high_count_ = 0;
    size_t last_unknown_count_ = 0;
    
    size_t total_original_bytes_ = 0;
    size_t total_compressed_bytes_ = 0;
    
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_refined_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_local_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr targets_sub_;
    rclcpp::Publisher<std_msgs::msg::ByteMultiArray>::SharedPtr compressed_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DataCompressionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
