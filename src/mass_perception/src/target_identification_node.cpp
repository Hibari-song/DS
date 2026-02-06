/**
 * @file target_identification_node.cpp
 * @brief Dynamic Target Identification Node
 * 
 * 动态目标辨识节点
 * 区分真实目标与海浪干扰
 * 
 * @author Song Zihao
 * @date 2025-01
 */

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <algorithm>
#include <cmath>

#include "mass_perception/evidence_theory.hpp"
#include "mass_perception/grid_map.hpp"
#include "mass_perception/target_discriminator.hpp"

using namespace mass_perception;

class TargetIdentificationNode : public rclcpp::Node {
public:
    TargetIdentificationNode() : Node("target_identification_node") {
        // 参数
        this->declare_parameter("confirmation_threshold", 5);
        this->declare_parameter("loss_threshold", 10);
        this->declare_parameter("grid_resolution", 1.0);
        this->declare_parameter("update_rate", 10.0);
        this->declare_parameter("algorithm_level", 3);
        this->declare_parameter("grid_topic", std::string("auto"));
        this->declare_parameter("grid_topic_refined", std::string("/mass/risk_grid_map_local_refined"));
        this->declare_parameter("grid_topic_local", std::string("/mass/risk_grid_map_local"));
        this->declare_parameter("grid_fallback_timeout", 1.0);
        
        int confirm_thresh = this->get_parameter("confirmation_threshold").as_int();
        int loss_thresh = this->get_parameter("loss_threshold").as_int();
        grid_resolution_ = this->get_parameter("grid_resolution").as_double();
        double update_rate = this->get_parameter("update_rate").as_double();
        int algorithm_level = this->get_parameter("algorithm_level").as_int();
        grid_topic_mode_ = this->get_parameter("grid_topic").as_string();
        grid_topic_refined_ = this->get_parameter("grid_topic_refined").as_string();
        grid_topic_local_ = this->get_parameter("grid_topic_local").as_string();
        grid_fallback_timeout_ = this->get_parameter("grid_fallback_timeout").as_double();
        
        // 初始化辨识器
        discriminator_ = std::make_unique<DynamicTargetDiscriminator>(
            confirm_thresh, loss_thresh, algorithm_level);
        
        // 初始化内部栅格地图
        grid_map_ = std::make_unique<RiskGridMap>(200.0, 200.0, grid_resolution_, -100.0, -100.0);
        
        // 订阅栅格地图
        if (grid_topic_mode_.empty() || grid_topic_mode_ == "auto") {
            grid_refined_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
                grid_topic_refined_, 10,
                std::bind(&TargetIdentificationNode::gridRefinedCallback, this, std::placeholders::_1));
            grid_local_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
                grid_topic_local_, 10,
                std::bind(&TargetIdentificationNode::gridLocalCallback, this, std::placeholders::_1));
        } else {
            grid_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
                grid_topic_mode_, 10,
                std::bind(&TargetIdentificationNode::gridCallback, this, std::placeholders::_1));
        }
        
        // 发布确认目标
        targets_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
            "/mass/confirmed_targets", 10);
        
        // 发布可视化
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/mass/target_markers", 10);
        
        // 发布统计
        stats_pub_ = this->create_publisher<std_msgs::msg::String>(
            "/mass/target_stats", 10);
        
        // 定时器
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate)),
            std::bind(&TargetIdentificationNode::timerCallback, this));
        
        RCLCPP_INFO(this->get_logger(), 
            "Target Identification Node started. Confirm: %d frames, Loss: %d frames",
            confirm_thresh, loss_thresh);
    }

private:
    void gridCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        handleGrid(msg);
    }

    void gridRefinedCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        last_refined_time_ = this->now().seconds();
        handleGrid(msg);
    }

    void gridLocalCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        double now_time = this->now().seconds();
        if (last_refined_time_ > 0.0 &&
            grid_fallback_timeout_ > 0.0 &&
            (now_time - last_refined_time_) < grid_fallback_timeout_) {
            return;
        }
        handleGrid(msg);
    }

    void handleGrid(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        ensureGridMap(*msg);
        
        // 更新内部栅格地图
        double current_time = this->now().seconds();
        
        for (size_t i = 0; i < msg->data.size(); ++i) {
            int r = i / msg->info.width;
            int c = i % msg->info.width;
            
            if (r < grid_map_->rows() && c < grid_map_->cols()) {
                GridCell& cell = grid_map_->getCell(r, c);
                
                int8_t value = msg->data[i];
                if (value == -1) {
                    cell.bpa = BPA(0.0, 0.0, 1.0);  // 未知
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
            grid_resolution_ = res;
        }
    }
    
    void timerCallback() {
        if (!grid_received_) return;
        
        double current_time = this->now().seconds();
        
        std::lock_guard<std::mutex> lock(mutex_);
        
        // 处理栅格地图，更新目标状态
        discriminator_->processGridMap(*grid_map_, current_time);
        
        // 发布确认目标
        publishConfirmedTargets();
        
        // 发布可视化
        publishVisualization();
        
        // 发布统计
        publishStats();
    }
    
    void publishConfirmedTargets() {
        auto confirmed = discriminator_->getConfirmedTargets();
        
        auto msg = std::make_unique<geometry_msgs::msg::PoseArray>();
        msg->header.stamp = this->now();
        msg->header.frame_id = "world";
        
        for (const auto& target : confirmed) {
            geometry_msgs::msg::Pose pose;
            pose.position.x = target.position.x();
            pose.position.y = target.position.y();
            pose.position.z = target.position.z();
            
            // 航向转四元数
            double half_yaw = target.heading / 2.0;
            pose.orientation.w = std::cos(half_yaw);
            pose.orientation.z = std::sin(half_yaw);
            
            msg->poses.push_back(pose);
        }
        
        targets_pub_->publish(std::move(msg));
    }
    
    void publishVisualization() {
        auto markers = std::make_unique<visualization_msgs::msg::MarkerArray>();
        const auto& all_targets = discriminator_->getAllTargets();
        
        int marker_id = 0;
        
        for (const auto& [id, target] : all_targets) {
            // 目标位置标记
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = "world";
            marker.header.stamp = this->now();
            marker.ns = "targets";
            marker.id = marker_id++;
            marker.type = visualization_msgs::msg::Marker::CYLINDER;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.pose.position.x = target.position.x();
            marker.pose.position.y = target.position.y();
            marker.pose.position.z = 0.5;
            marker.scale.x = 3.0;
            marker.scale.y = 3.0;
            marker.scale.z = 1.0;
            
            // 根据状态设置颜色
            switch (target.status) {
                case TargetStatus::CONFIRMED:
                    marker.color.r = 0.0; marker.color.g = 1.0; marker.color.b = 0.0;
                    break;
                case TargetStatus::CANDIDATE:
                    marker.color.r = 1.0; marker.color.g = 1.0; marker.color.b = 0.0;
                    break;
                case TargetStatus::WAVE:
                    marker.color.r = 0.0; marker.color.g = 0.5; marker.color.b = 1.0;
                    break;
                default:
                    marker.color.r = 0.5; marker.color.g = 0.5; marker.color.b = 0.5;
            }
            marker.color.a = 0.8;
            
            markers->markers.push_back(marker);
            
            // 速度箭头
            if (target.velocity.head<2>().norm() > 0.1) {
                visualization_msgs::msg::Marker arrow;
                arrow.header = marker.header;
                arrow.ns = "velocities";
                arrow.id = marker_id++;
                arrow.type = visualization_msgs::msg::Marker::ARROW;
                arrow.action = visualization_msgs::msg::Marker::ADD;
                
                geometry_msgs::msg::Point start, end;
                start.x = target.position.x();
                start.y = target.position.y();
                start.z = 1.0;
                end.x = target.position.x() + target.velocity.x() * 5.0;
                end.y = target.position.y() + target.velocity.y() * 5.0;
                end.z = 1.0;
                
                arrow.points.push_back(start);
                arrow.points.push_back(end);
                arrow.scale.x = 0.3;
                arrow.scale.y = 0.6;
                arrow.color.r = 1.0;
                arrow.color.g = 0.5;
                arrow.color.a = 0.8;
                
                markers->markers.push_back(arrow);
            }
            
            // ID标签
            visualization_msgs::msg::Marker text;
            text.header = marker.header;
            text.ns = "labels";
            text.id = marker_id++;
            text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            text.action = visualization_msgs::msg::Marker::ADD;
            text.pose.position.x = target.position.x();
            text.pose.position.y = target.position.y();
            text.pose.position.z = 2.0;
            text.scale.z = 1.5;
            text.color.r = 1.0;
            text.color.g = 1.0;
            text.color.b = 1.0;
            text.color.a = 1.0;
            
            std::string status_str;
            switch (target.status) {
                case TargetStatus::CONFIRMED: status_str = "CONFIRMED"; break;
                case TargetStatus::CANDIDATE: status_str = "CANDIDATE"; break;
                case TargetStatus::WAVE: status_str = "WAVE"; break;
                default: status_str = "UNKNOWN";
            }
            
            char buf[64];
            snprintf(buf, sizeof(buf), "T%d [%s]\nConf: %.1f%%", 
                     target.id, status_str.c_str(), target.confidence * 100);
            text.text = buf;
            
            markers->markers.push_back(text);
            
            // 轨迹线
            if (target.trajectory.size() > 2) {
                visualization_msgs::msg::Marker line;
                line.header = marker.header;
                line.ns = "trajectories";
                line.id = marker_id++;
                line.type = visualization_msgs::msg::Marker::LINE_STRIP;
                line.action = visualization_msgs::msg::Marker::ADD;
                line.scale.x = 0.2;
                line.color.r = 0.8;
                line.color.g = 0.8;
                line.color.b = 0.0;
                line.color.a = 0.6;
                
                for (const auto& pos : target.trajectory) {
                    geometry_msgs::msg::Point p;
                    p.x = pos.x();
                    p.y = pos.y();
                    p.z = 0.1;
                    line.points.push_back(p);
                }
                
                markers->markers.push_back(line);
            }
        }
        
        marker_pub_->publish(std::move(markers));
    }
    
    void publishStats() {
        const auto& all_targets = discriminator_->getAllTargets();
        
        int confirmed = 0, candidates = 0, waves = 0;
        for (const auto& [id, target] : all_targets) {
            switch (target.status) {
                case TargetStatus::CONFIRMED: confirmed++; break;
                case TargetStatus::CANDIDATE: candidates++; break;
                case TargetStatus::WAVE: waves++; break;
                default: break;
            }
        }
        
        char buffer[128];
        snprintf(buffer, sizeof(buffer),
            "Targets: Confirmed=%d, Candidates=%d, Waves=%d, Total=%zu",
            confirmed, candidates, waves, all_targets.size());
        
        auto msg = std::make_unique<std_msgs::msg::String>();
        msg->data = buffer;
        stats_pub_->publish(std::move(msg));
    }
    
    std::unique_ptr<DynamicTargetDiscriminator> discriminator_;
    std::unique_ptr<RiskGridMap> grid_map_;
    std::mutex mutex_;
    
    double grid_resolution_;
    bool grid_received_ = false;
    std::string grid_topic_mode_;
    std::string grid_topic_refined_;
    std::string grid_topic_local_;
    double grid_fallback_timeout_ = 1.0;
    double last_refined_time_ = -1.0;
    
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_refined_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_local_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr targets_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TargetIdentificationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
