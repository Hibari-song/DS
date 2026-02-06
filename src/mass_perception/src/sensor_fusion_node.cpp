/**
 * @file sensor_fusion_node.cpp
 * @brief Multi-Sensor Fusion ROS2 Node
 * 
 * 多源传感器融合节点
 * 订阅LiDAR/雷达/相机数据，进行融合并发布栅格地图
 * 
 * @author Song Zihao
 * @date 2025-01
 */

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/float64.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <mutex>
#include <memory>
#include <algorithm>
#include <atomic>

#include "mass_perception/evidence_theory.hpp"
#include "mass_perception/grid_map.hpp"
#include "mass_perception/sensor_models.hpp"

using namespace mass_perception;

class SensorFusionNode : public rclcpp::Node {
public:
    SensorFusionNode() : Node("sensor_fusion_node") {
        // 声明参数
        this->declare_parameter("grid_width", 200.0);
        this->declare_parameter("grid_height", 200.0);
        this->declare_parameter("grid_resolution", 1.0);
        this->declare_parameter("origin_x", -100.0);
        this->declare_parameter("origin_y", -100.0);
        this->declare_parameter("update_rate", 10.0);
        this->declare_parameter("weather_condition", 0);  // 0=CLEAR
        this->declare_parameter("sea_state", 2);          // 2=SLIGHT
        this->declare_parameter("algorithm_level", 3);    // 1-3
        this->declare_parameter("prefer_scan", true);     // Prefer LaserScan when available
        this->declare_parameter("local_map_enabled", true);
        this->declare_parameter("local_map_forward", 120.0);
        this->declare_parameter("local_map_backward", 0.0);
        this->declare_parameter("local_map_half_width", 40.0);
        this->declare_parameter("local_map_resolution", 1.0);
        this->declare_parameter("local_map_frame", std::string("wamv/base_link"));
        this->declare_parameter("local_map_radius", 120.0);
        this->declare_parameter("max_lidar_rate", 5.0);
        this->declare_parameter("max_scan_rate", 5.0);
        this->declare_parameter("scan_fallback_timeout", 1.0);
        this->declare_parameter("use_temporal_stability", true);
        this->declare_parameter("stability_weight", 0.3);
        this->declare_parameter("unknown_penalty", 0.15);
        
        // 获取参数
        double width = this->get_parameter("grid_width").as_double();
        double height = this->get_parameter("grid_height").as_double();
        double resolution = this->get_parameter("grid_resolution").as_double();
        double origin_x = this->get_parameter("origin_x").as_double();
        double origin_y = this->get_parameter("origin_y").as_double();
        double update_rate = this->get_parameter("update_rate").as_double();
        
        weather_ = static_cast<WeatherCondition>(
            this->get_parameter("weather_condition").as_int());
        sea_state_ = static_cast<SeaState>(
            this->get_parameter("sea_state").as_int());
        algorithm_level_ = this->get_parameter("algorithm_level").as_int();
        prefer_scan_ = this->get_parameter("prefer_scan").as_bool();
        local_map_enabled_ = this->get_parameter("local_map_enabled").as_bool();
        local_map_forward_ = this->get_parameter("local_map_forward").as_double();
        local_map_backward_ = this->get_parameter("local_map_backward").as_double();
        local_map_half_width_ = this->get_parameter("local_map_half_width").as_double();
        local_map_resolution_ = this->get_parameter("local_map_resolution").as_double();
        local_map_frame_ = this->get_parameter("local_map_frame").as_string();
        local_map_radius_ = this->get_parameter("local_map_radius").as_double();
        max_lidar_rate_ = this->get_parameter("max_lidar_rate").as_double();
        max_scan_rate_ = this->get_parameter("max_scan_rate").as_double();
        scan_fallback_timeout_ = this->get_parameter("scan_fallback_timeout").as_double();
        use_temporal_stability_ = this->get_parameter("use_temporal_stability").as_bool();
        stability_weight_ = this->get_parameter("stability_weight").as_double();
        unknown_penalty_ = this->get_parameter("unknown_penalty").as_double();
        
        // 初始化栅格地图
        grid_map_ = std::make_unique<RiskGridMap>(
            width, height, resolution, origin_x, origin_y);
        
        // 订阅传感器数据
        auto sensor_qos = rclcpp::SensorDataQoS();
        sensor_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        timer_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        pose_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

        rclcpp::SubscriptionOptions sensor_opts;
        sensor_opts.callback_group = sensor_group_;
        rclcpp::SubscriptionOptions pose_opts;
        pose_opts.callback_group = pose_group_;

        lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "lidar_points", sensor_qos,
            std::bind(&SensorFusionNode::lidarCallback, this, std::placeholders::_1),
            sensor_opts);

        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "lidar_scan", sensor_qos,
            std::bind(&SensorFusionNode::scanCallback, this, std::placeholders::_1),
            sensor_opts);
        
        // 可以添加更多传感器订阅...
        // radar_sub_ = ...
        // camera_sub_ = ...
        
        // 订阅船舶位置（用于坐标变换）
        pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "wamv_pose", sensor_qos,
            std::bind(&SensorFusionNode::poseCallback, this, std::placeholders::_1),
            pose_opts);
        
        // 发布栅格地图
        grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/mass/risk_grid_map", 10);

        local_grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/mass/risk_grid_map_local", 10);
        
        // 发布可视化
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/mass/risk_visualization", 10);
        
        // 发布融合统计
        stats_pub_ = this->create_publisher<std_msgs::msg::Float64>(
            "/mass/fusion_uncertainty", 10);
        
        // 创建定时器
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate)),
            std::bind(&SensorFusionNode::publishGridMap, this),
            timer_group_);
        
        RCLCPP_INFO(this->get_logger(), 
            "Sensor Fusion Node started. Grid: %.0fx%.0fm, Resolution: %.1fm",
            width, height, resolution);
    }

private:
    void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        double now_time = this->now().seconds();
        if (max_lidar_rate_ > 0.0) {
            double min_dt = 1.0 / max_lidar_rate_;
            if ((now_time - last_lidar_process_time_.load()) < min_dt) {
                return;
            }
            last_lidar_process_time_.store(now_time);
        }
        double last_scan = last_scan_time_.load();
        if (prefer_scan_ && scan_received_.load()) {
            if (scan_fallback_timeout_ <= 0.0 || (last_scan > 0.0 && (now_time - last_scan) < scan_fallback_timeout_)) {
                return;
            }
        }
        lidar_received_.store(true);
        double vehicle_x = 0.0;
        double vehicle_y = 0.0;
        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            vehicle_x = vehicle_x_;
            vehicle_y = vehicle_y_;
        }
        // 转换点云
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::fromROSMsg(*msg, *cloud);
        
        double current_time = now_time;

        // 点云降采样以保证实时性
        size_t total_points = cloud->points.size();
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "LiDAR callback received: %zu points", total_points);
        size_t max_points = 20000;
        if (algorithm_level_ == 2) {
            max_points = 8000;
        } else if (algorithm_level_ >= 3) {
            max_points = 4000;
        }
        size_t stride = 1;
        if (total_points > max_points && max_points > 0) {
            stride = std::max<size_t>(1, total_points / max_points);
        }

        // 处理每个点
        for (size_t i = 0; i < total_points; i += stride) {
            const auto& point = cloud->points[i];
            if (std::isnan(point.x) || std::isnan(point.y)) continue;
            
            // 转换到世界坐标
            double world_x = point.x + vehicle_x;
            double world_y = point.y + vehicle_y;
            double distance = std::sqrt(point.x * point.x + point.y * point.y);
            
            // 创建传感器观测
            SensorObservation obs;
            obs.x = world_x;
            obs.y = world_y;
            obs.z = point.z;
            obs.distance = distance;
            obs.intensity = point.intensity;
            obs.confidence = std::min(1.0, point.intensity / 100.0 + 0.5);
            obs.is_detection = true;
            
            // 转换为BPA
            BPA bpa = LiDARModel::observationToBPA(obs, weather_, sea_state_);

            // 算法迭代：根据环境调整不确定性
            if (algorithm_level_ >= 2) {
                SensorReliability rel = LiDARModel::computeReliability(obs.distance, weather_, sea_state_);
                double overall = std::clamp(rel.overallReliability(), 0.0, 1.0);
                bpa.occupied *= overall;
                bpa.free *= overall;
                bpa.unknown = 1.0 - (bpa.occupied + bpa.free);
                bpa.normalize();
            }
            if (algorithm_level_ >= 3) {
                double sea_penalty = 0.05 * static_cast<int>(sea_state_);
                double extra_unknown = std::clamp(sea_penalty, 0.0, 0.5);
                bpa.unknown = std::min(1.0, bpa.unknown + extra_unknown * (1.0 - bpa.unknown));
                bpa.normalize();
            }

            // 自适应free-space可信度
            BPA free_bpa(0.0, 0.8, 0.2);
            if (algorithm_level_ >= 2) {
                SensorReliability rel = LiDARModel::computeReliability(obs.distance, weather_, sea_state_);
                double overall = std::clamp(rel.overallReliability(), 0.0, 1.0);
                double free_conf = 0.6 + 0.3 * overall;
                free_conf -= 0.05 * static_cast<int>(sea_state_);
                free_conf = std::clamp(free_conf, 0.4, 0.95);
                free_bpa = BPA(0.0, free_conf, 1.0 - free_conf);
            }

            // 使用射线更新栅格地图
            grid_map_->updateRay(vehicle_x, vehicle_y, world_x, world_y, bpa, current_time, free_bpa);
        }
        
        lidar_received_.store(true);
    }
    
    void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        vehicle_x_ = msg->pose.position.x;
        vehicle_y_ = msg->pose.position.y;
        // 仅考虑平面航向
        double z = msg->pose.orientation.z;
        double w = msg->pose.orientation.w;
        vehicle_yaw_ = std::atan2(2.0 * w * z, 1.0 - 2.0 * z * z);
    }

    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        double current_time = this->now().seconds();
        if (max_scan_rate_ > 0.0) {
            double min_dt = 1.0 / max_scan_rate_;
            if ((current_time - last_scan_process_time_.load()) < min_dt) {
                return;
            }
            last_scan_process_time_.store(current_time);
        }

        lidar_received_.store(true);
        scan_received_.store(true);
        last_scan_time_.store(current_time);
        double vehicle_x = 0.0;
        double vehicle_y = 0.0;
        double vehicle_yaw = 0.0;
        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            vehicle_x = vehicle_x_;
            vehicle_y = vehicle_y_;
            vehicle_yaw = vehicle_yaw_;
        }

        // 降采样
        size_t total_beams = msg->ranges.size();
        size_t max_beams = (algorithm_level_ >= 3) ? 1200 : (algorithm_level_ == 2 ? 2000 : 4000);
        size_t stride = 1;
        if (total_beams > max_beams && max_beams > 0) {
            stride = std::max<size_t>(1, total_beams / max_beams);
        }

        for (size_t i = 0; i < total_beams; i += stride) {
            float range = msg->ranges[i];
            if (!std::isfinite(range)) continue;
            if (range < msg->range_min || range > msg->range_max) continue;

            double angle = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
            double lx = range * std::cos(angle);
            double ly = range * std::sin(angle);

            // 旋转到世界坐标
            double cos_yaw = std::cos(vehicle_yaw);
            double sin_yaw = std::sin(vehicle_yaw);
            double world_x = vehicle_x + cos_yaw * lx - sin_yaw * ly;
            double world_y = vehicle_y + sin_yaw * lx + cos_yaw * ly;

            SensorObservation obs;
            obs.x = world_x;
            obs.y = world_y;
            obs.z = 0.0;
            obs.distance = range;
            obs.intensity = 1.0;
            obs.confidence = 0.9;
            obs.is_detection = true;

            BPA bpa = LiDARModel::observationToBPA(obs, weather_, sea_state_);

            BPA free_bpa(0.0, 0.8, 0.2);
            if (algorithm_level_ >= 2) {
                SensorReliability rel = LiDARModel::computeReliability(obs.distance, weather_, sea_state_);
                double overall = std::clamp(rel.overallReliability(), 0.0, 1.0);
                double free_conf = 0.6 + 0.3 * overall;
                free_conf -= 0.05 * static_cast<int>(sea_state_);
                free_conf = std::clamp(free_conf, 0.4, 0.95);
                free_bpa = BPA(0.0, free_conf, 1.0 - free_conf);
            }

            grid_map_->updateRay(vehicle_x, vehicle_y, world_x, world_y, bpa, current_time, free_bpa);
        }
    }
    
    void publishGridMap() {
        if (!lidar_received_.load()) return;
        
        double current_time = this->now().seconds();

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "Publishing risk grid maps...");
        
        // 全局时间衰减
        grid_map_->applyGlobalDecay(current_time, 0.05);
        
        // 创建OccupancyGrid消息
        auto grid_msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        grid_msg->header.stamp = this->now();
        grid_msg->header.frame_id = "world";
        grid_msg->info.resolution = grid_map_->resolution();
        grid_msg->info.width = grid_map_->cols();
        grid_msg->info.height = grid_map_->rows();
        grid_msg->info.origin.position.x = grid_map_->originX();
        grid_msg->info.origin.position.y = grid_map_->originY();
        
        grid_msg->data.resize(grid_map_->rows() * grid_map_->cols());
        
        double total_uncertainty = 0.0;
        int cell_count = 0;
        {
            auto map_lock = grid_map_->acquireLock();
            for (int r = 0; r < grid_map_->rows(); ++r) {
                for (int c = 0; c < grid_map_->cols(); ++c) {
                    const GridCell& cell = grid_map_->getCell(r, c);
                    
                    // 转换为OccupancyGrid格式 (-1=未知, 0-100=占用概率)
                    int8_t value;
                    if (cell.bpa.unknown > 0.7) {
                        value = -1;  // 未知
                    } else {
                        value = static_cast<int8_t>(cell.bpa.occupied * 100);
                    }
                    
                    grid_msg->data[r * grid_map_->cols() + c] = value;
                    
                    total_uncertainty += cell.bpa.uncertainty();
                    cell_count++;
                }
            }
        }
        
        grid_pub_->publish(std::move(grid_msg));
        
        // 发布不确定性统计
        auto stats_msg = std::make_unique<std_msgs::msg::Float64>();
        stats_msg->data = total_uncertainty / cell_count;
        stats_pub_->publish(std::move(stats_msg));
        
        // 发布可视化标记
        publishVisualization();

        if (local_map_enabled_) {
            publishLocalGridMap();
        }
    }

    void publishLocalGridMap() {
        double resolution = local_map_resolution_;
        if (resolution <= 0.0) {
            resolution = grid_map_->resolution();
        }
        double forward = std::max(0.1, local_map_forward_);
        double backward = std::max(0.0, local_map_backward_);
        double half_width = std::max(1.0, local_map_half_width_);
        int cols = static_cast<int>(std::ceil((forward + backward) / resolution));
        int rows = static_cast<int>(std::ceil((2.0 * half_width) / resolution));

        auto grid_msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        grid_msg->header.stamp = this->now();
        grid_msg->header.frame_id = local_map_frame_;
        grid_msg->info.resolution = resolution;
        grid_msg->info.width = static_cast<uint32_t>(cols);
        grid_msg->info.height = static_cast<uint32_t>(rows);
        grid_msg->info.origin.position.x = -backward;
        grid_msg->info.origin.position.y = -half_width;
        grid_msg->info.origin.position.z = 0.0;
        grid_msg->info.origin.orientation.w = 1.0;

        grid_msg->data.resize(rows * cols);

        double vehicle_x = 0.0;
        double vehicle_y = 0.0;
        double vehicle_yaw = 0.0;
        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            vehicle_x = vehicle_x_;
            vehicle_y = vehicle_y_;
            vehicle_yaw = vehicle_yaw_;
        }
        double cos_yaw = std::cos(vehicle_yaw);
        double sin_yaw = std::sin(vehicle_yaw);

        {
            auto map_lock = grid_map_->acquireLock();
            for (int r = 0; r < rows; ++r) {
                for (int c = 0; c < cols; ++c) {
                    double local_x = -backward + (c + 0.5) * resolution;
                    double local_y = (r + 0.5) * resolution - half_width;

                    double world_x = vehicle_x + cos_yaw * local_x - sin_yaw * local_y;
                    double world_y = vehicle_y + sin_yaw * local_x + cos_yaw * local_y;

                    int gr, gc;
                    int8_t value = -1;
                    double radius = local_map_radius_;
                    if (radius > 0.0) {
                        double dist = std::sqrt(local_x * local_x + local_y * local_y);
                        if (dist > radius) {
                            grid_msg->data[r * cols + c] = -1;
                            continue;
                        }
                    }
                    if (grid_map_->worldToGrid(world_x, world_y, gr, gc)) {
                        const GridCell& cell = grid_map_->getCell(gr, gc);
                        if (cell.bpa.unknown > 0.7) {
                            value = -1;
                        } else {
                            double occ = cell.bpa.occupied;
                            if (use_temporal_stability_) {
                                double stability = cell.temporalStability();
                                double gain = (1.0 - stability_weight_) + stability_weight_ * stability;
                                double risk = occ * gain;
                                if (cell.bpa.unknown > 0.0) {
                                    risk -= unknown_penalty_ * cell.bpa.unknown * (1.0 - stability);
                                }
                                occ = std::clamp(risk, 0.0, 1.0);
                            }
                            value = static_cast<int8_t>(occ * 100);
                        }
                    }
                    grid_msg->data[r * cols + c] = value;
                }
            }
        }

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "Publishing local grid: %dx%d", cols, rows);
        local_grid_pub_->publish(std::move(grid_msg));
    }
    
    void publishVisualization() {
        auto markers = std::make_unique<visualization_msgs::msg::MarkerArray>();
        
        // 高风险区域标记
        auto high_risk = grid_map_->getHighRiskCells(0.7);
        
        visualization_msgs::msg::Marker risk_marker;
        risk_marker.header.frame_id = "world";
        risk_marker.header.stamp = this->now();
        risk_marker.ns = "high_risk";
        risk_marker.id = 0;
        risk_marker.type = visualization_msgs::msg::Marker::POINTS;
        risk_marker.action = visualization_msgs::msg::Marker::ADD;
        risk_marker.scale.x = grid_map_->resolution();
        risk_marker.scale.y = grid_map_->resolution();
        risk_marker.color.r = 1.0;
        risk_marker.color.a = 0.8;
        
        for (const auto& pos : high_risk) {
            geometry_msgs::msg::Point p;
            p.x = pos.x();
            p.y = pos.y();
            p.z = 0.5;
            risk_marker.points.push_back(p);
        }
        markers->markers.push_back(risk_marker);
        
        // 未知区域标记
        auto uncertain = grid_map_->getUncertainCells(0.7);
        
        visualization_msgs::msg::Marker uncertain_marker;
        uncertain_marker.header.frame_id = "world";
        uncertain_marker.header.stamp = this->now();
        uncertain_marker.ns = "uncertain";
        uncertain_marker.id = 1;
        uncertain_marker.type = visualization_msgs::msg::Marker::POINTS;
        uncertain_marker.action = visualization_msgs::msg::Marker::ADD;
        uncertain_marker.scale.x = grid_map_->resolution();
        uncertain_marker.scale.y = grid_map_->resolution();
        uncertain_marker.color.r = 0.5;
        uncertain_marker.color.g = 0.5;
        uncertain_marker.color.b = 0.5;
        uncertain_marker.color.a = 0.5;
        
        for (const auto& pos : uncertain) {
            geometry_msgs::msg::Point p;
            p.x = pos.x();
            p.y = pos.y();
            p.z = 0.1;
            uncertain_marker.points.push_back(p);
        }
        markers->markers.push_back(uncertain_marker);
        
        marker_pub_->publish(std::move(markers));
    }
    
    // 成员变量
    std::unique_ptr<RiskGridMap> grid_map_;
    std::mutex pose_mutex_;
    
    WeatherCondition weather_;
    SeaState sea_state_;
    int algorithm_level_ = 3;
    bool prefer_scan_ = true;
    std::atomic<double> last_scan_time_{-1.0};
    double scan_fallback_timeout_ = 1.0;
    bool local_map_enabled_ = true;
    double local_map_forward_ = 120.0;
    double local_map_backward_ = 0.0;
    double local_map_half_width_ = 40.0;
    double local_map_resolution_ = 1.0;
    std::string local_map_frame_ = "wamv/base_link";
    double local_map_radius_ = 120.0;
    double max_lidar_rate_ = 5.0;
    double max_scan_rate_ = 5.0;
    std::atomic<double> last_lidar_process_time_{-1.0};
    std::atomic<double> last_scan_process_time_{-1.0};
    bool use_temporal_stability_ = true;
    double stability_weight_ = 0.3;
    double unknown_penalty_ = 0.15;
    
    double vehicle_x_ = 0.0;
    double vehicle_y_ = 0.0;
    double vehicle_yaw_ = 0.0;
    std::atomic<bool> lidar_received_{false};
    std::atomic<bool> scan_received_{false};
    
    // 订阅者
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    
    // 发布者
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr local_grid_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr stats_pub_;
    
    // 定时器
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::CallbackGroup::SharedPtr sensor_group_;
    rclcpp::CallbackGroup::SharedPtr timer_group_;
    rclcpp::CallbackGroup::SharedPtr pose_group_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SensorFusionNode>();
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
    exec.add_node(node);
    exec.spin();
    rclcpp::shutdown();
    return 0;
}
