/**
 * @file grid_map_node.cpp
 * @brief Grid Map Publisher Node
 * 
 * 栅格地图管理节点
 * 维护和发布环境风险栅格地图
 * 
 * @author Song Zihao
 * @date 2025-01
 */

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "mass_perception/evidence_theory.hpp"
#include "mass_perception/grid_map.hpp"

using namespace mass_perception;

class GridMapNode : public rclcpp::Node {
public:
    GridMapNode() : Node("grid_map_node") {
        // 参数
        this->declare_parameter("grid_width", 200.0);
        this->declare_parameter("grid_height", 200.0);
        this->declare_parameter("grid_resolution", 1.0);
        this->declare_parameter("origin_x", -100.0);
        this->declare_parameter("origin_y", -100.0);
        this->declare_parameter("publish_rate", 5.0);
        
        double width = this->get_parameter("grid_width").as_double();
        double height = this->get_parameter("grid_height").as_double();
        double resolution = this->get_parameter("grid_resolution").as_double();
        double origin_x = this->get_parameter("origin_x").as_double();
        double origin_y = this->get_parameter("origin_y").as_double();
        double publish_rate = this->get_parameter("publish_rate").as_double();
        
        // 初始化栅格地图
        grid_map_ = std::make_unique<RiskGridMap>(
            width, height, resolution, origin_x, origin_y);
        
        // 发布者
        grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/mass/grid_map", 10);
        
        risk_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/mass/risk_markers", 10);
        
        stats_pub_ = this->create_publisher<std_msgs::msg::String>(
            "/mass/grid_stats", 10);
        
        // 定时器
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / publish_rate)),
            std::bind(&GridMapNode::timerCallback, this));
        
        RCLCPP_INFO(this->get_logger(), 
            "Grid Map Node started. Size: %dx%d cells", 
            grid_map_->cols(), grid_map_->rows());
    }

private:
    void timerCallback() {
        publishOccupancyGrid();
        publishRiskMarkers();
        publishStats();
    }
    
    void publishOccupancyGrid() {
        auto msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        msg->header.stamp = this->now();
        msg->header.frame_id = "world";
        
        msg->info.resolution = grid_map_->resolution();
        msg->info.width = grid_map_->cols();
        msg->info.height = grid_map_->rows();
        msg->info.origin.position.x = grid_map_->originX();
        msg->info.origin.position.y = grid_map_->originY();
        
        msg->data.resize(grid_map_->rows() * grid_map_->cols());
        
        for (int r = 0; r < grid_map_->rows(); ++r) {
            for (int c = 0; c < grid_map_->cols(); ++c) {
                const GridCell& cell = grid_map_->getCell(r, c);
                
                int8_t value;
                if (cell.bpa.unknown > 0.7) {
                    value = -1;
                } else {
                    value = static_cast<int8_t>(cell.bpa.occupied * 100);
                }
                
                msg->data[r * grid_map_->cols() + c] = value;
            }
        }
        
        grid_pub_->publish(std::move(msg));
    }
    
    void publishRiskMarkers() {
        auto markers = std::make_unique<visualization_msgs::msg::MarkerArray>();
        int marker_id = 0;
        
        // 不同风险等级的颜色
        std::vector<std::array<float, 4>> colors = {
            {0.0f, 1.0f, 0.0f, 0.3f},   // 绿色 - 安全
            {1.0f, 1.0f, 0.0f, 0.5f},   // 黄色 - 低风险
            {1.0f, 0.5f, 0.0f, 0.6f},   // 橙色 - 中风险
            {1.0f, 0.0f, 0.0f, 0.8f},   // 红色 - 高风险
            {0.5f, 0.5f, 0.5f, 0.4f}    // 灰色 - 未知
        };
        
        // 为每个风险等级创建标记
        for (int level = 0; level <= 4; ++level) {
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = "world";
            marker.header.stamp = this->now();
            marker.ns = "risk_level_" + std::to_string(level);
            marker.id = marker_id++;
            marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.scale.x = grid_map_->resolution();
            marker.scale.y = grid_map_->resolution();
            marker.scale.z = 0.1;
            marker.color.r = colors[level][0];
            marker.color.g = colors[level][1];
            marker.color.b = colors[level][2];
            marker.color.a = colors[level][3];
            
            for (int r = 0; r < grid_map_->rows(); ++r) {
                for (int c = 0; c < grid_map_->cols(); ++c) {
                    const GridCell& cell = grid_map_->getCell(r, c);
                    if (cell.getRiskLevel() == level) {
                        double x, y;
                        grid_map_->gridToWorld(r, c, x, y);
                        
                        geometry_msgs::msg::Point p;
                        p.x = x;
                        p.y = y;
                        p.z = 0.05;
                        marker.points.push_back(p);
                    }
                }
            }
            
            if (!marker.points.empty()) {
                markers->markers.push_back(marker);
            }
        }
        
        risk_pub_->publish(std::move(markers));
    }
    
    void publishStats() {
        int high_risk = 0, medium_risk = 0, low_risk = 0, unknown = 0, safe = 0;
        double total_uncertainty = 0.0;
        
        for (int r = 0; r < grid_map_->rows(); ++r) {
            for (int c = 0; c < grid_map_->cols(); ++c) {
                const GridCell& cell = grid_map_->getCell(r, c);
                total_uncertainty += cell.bpa.uncertainty();
                
                switch (cell.getRiskLevel()) {
                    case 0: safe++; break;
                    case 1: low_risk++; break;
                    case 2: medium_risk++; break;
                    case 3: high_risk++; break;
                    case 4: unknown++; break;
                }
            }
        }
        
        int total = grid_map_->rows() * grid_map_->cols();
        double avg_uncertainty = total_uncertainty / total;
        
        char buffer[256];
        snprintf(buffer, sizeof(buffer),
            "Grid Stats: Safe=%d(%.1f%%), Low=%d, Med=%d, High=%d, Unknown=%d, AvgUncertainty=%.2f",
            safe, safe * 100.0 / total, low_risk, medium_risk, high_risk, unknown, avg_uncertainty);
        
        auto msg = std::make_unique<std_msgs::msg::String>();
        msg->data = buffer;
        stats_pub_->publish(std::move(msg));
    }
    
    std::unique_ptr<RiskGridMap> grid_map_;
    
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr risk_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GridMapNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
