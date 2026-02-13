/**
 * @file sensor_fusion_node.cpp
 * @brief Multi-Source Sensor Fusion ROS2 Node
 * 
 * 多源传感器融合节点 (研究内容一)
 * 
 * 核心改进：
 *   1. 真正接入三种传感器: LiDAR (PointCloud2/LaserScan), 毫米波雷达 (PointCloud2), 视觉相机 (Image)
 *   2. 每种传感器独立维护一张子栅格地图 (per-sensor grid)
 *   3. 逐栅格使用 Dempster-Shafer 自适应冲突消解融合三张子地图 → 输出融合风险栅格地图
 *   4. 传感器退化监控: 实时发布各传感器可信度状态
 *   5. 融合置信度地图: 额外发布每个栅格的不确定性/信度/似真度
 * 
 * 对应科研计划书 研究内容 1:
 *   - 分析复杂环境下传感器退化程度和能力边界
 *   - 建立各传感器检测可信模型, 计算各空间域中三种状态概率
 *   - 通过不同传感器的可信度进行自适应多源数据融合
 *   - 建立外部环境风险栅格地图
 * 
 * @author Song Zihao
 * @date 2025-01
 */

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <mutex>
#include <memory>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <string>

#include "mass_perception/evidence_theory.hpp"
#include "mass_perception/grid_map.hpp"
#include "mass_perception/sensor_models.hpp"

using namespace mass_perception;

// ============================================================
// 传感器类型枚举
// ============================================================
enum class SensorType { LIDAR, RADAR, CAMERA };
enum class FusedRiskState : uint8_t { SAFE = 0, WARNING = 1, DANGER = 2, UNKNOWN = 3 };

class SensorFusionNode : public rclcpp::Node {
public:
    SensorFusionNode() : Node("sensor_fusion_node") {
        declareParameters();
        loadParameters();
        initGridMaps();
        initSubscribers();
        initPublishers();
        initTimers();

        RCLCPP_INFO(this->get_logger(),
            "Multi-Source Sensor Fusion Node started. Grid: %.0fx%.0fm, Res: %.1fm, "
            "Sensors: LiDAR=%s Radar=%s Camera=%s",
            grid_width_, grid_height_, grid_resolution_,
            lidar_enabled_ ? "ON" : "OFF",
            radar_enabled_ ? "ON" : "OFF",
            camera_enabled_ ? "ON" : "OFF");
    }

private:
    // ============================================================
    // 参数声明与加载
    // ============================================================
    void declareParameters() {
        // Grid
        this->declare_parameter("grid_width", 200.0);
        this->declare_parameter("grid_height", 200.0);
        this->declare_parameter("grid_resolution", 1.0);
        this->declare_parameter("origin_x", -100.0);
        this->declare_parameter("origin_y", -100.0);
        this->declare_parameter("update_rate", 10.0);
        // Environment
        this->declare_parameter("weather_condition", 0);
        this->declare_parameter("sea_state", 2);
        this->declare_parameter("ambient_light", 1.0);
        this->declare_parameter("algorithm_level", 3);
        // Sensor enable flags
        this->declare_parameter("lidar_enabled", true);
        this->declare_parameter("radar_enabled", true);
        this->declare_parameter("camera_enabled", true);
        // LiDAR
        this->declare_parameter("prefer_scan", true);
        this->declare_parameter("max_lidar_rate", 5.0);
        this->declare_parameter("max_scan_rate", 5.0);
        this->declare_parameter("scan_fallback_timeout", 1.0);
        // Radar
        this->declare_parameter("max_radar_rate", 10.0);
        this->declare_parameter("radar_max_range", 200.0);
        this->declare_parameter("radar_fov", 120.0);
        // Camera
        this->declare_parameter("max_camera_rate", 5.0);
        this->declare_parameter("camera_max_range", 300.0);
        this->declare_parameter("camera_fov_h", 90.0);
        this->declare_parameter("camera_detection_topic", std::string("camera_detections"));
        // Local map
        this->declare_parameter("local_map_enabled", true);
        this->declare_parameter("local_map_forward", 120.0);
        this->declare_parameter("local_map_backward", 0.0);
        this->declare_parameter("local_map_half_width", 40.0);
        this->declare_parameter("local_map_resolution", 1.0);
        this->declare_parameter("local_map_frame", std::string("wamv/base_link"));
        this->declare_parameter("local_map_radius", 120.0);
        // Temporal stability
        this->declare_parameter("use_temporal_stability", true);
        this->declare_parameter("stability_weight", 0.3);
        this->declare_parameter("unknown_penalty", 0.15);
        // Water surface filtering (波浪过滤)
        this->declare_parameter("water_z_min", -0.5);    // 水面以下过滤阈值
        this->declare_parameter("water_z_max", 1.5);     // 水面以上过滤阈值 (WAM-V LiDAR ~1.8m高)
        this->declare_parameter("min_obstacle_height", 0.8); // 最小障碍物高度(m)
        this->declare_parameter("wave_bpa_discount", 0.3);   // 近水面点BPA折扣因子
        // Fusion
        this->declare_parameter("fusion_conflict_threshold", 0.3);
        this->declare_parameter("sensor_health_timeout", 3.0);
        // Vehicle pose source
        this->declare_parameter("use_gps_imu_pose", true);
        this->declare_parameter("gps_origin_auto_init", true);
        this->declare_parameter("gps_origin_lat", 0.0);
        this->declare_parameter("gps_origin_lon", 0.0);
        // Physics consistency & hysteresis
        this->declare_parameter("physics_consistency_enabled", true);
        this->declare_parameter("physics_smoothing_base", 0.28);
        this->declare_parameter("physics_persistence_gain", 0.55);
        this->declare_parameter("physics_unknown_rise_limit", 0.08);
        this->declare_parameter("physics_conflict_unknown_gain", 0.35);
        this->declare_parameter("warning_enter_threshold", 0.35);
        this->declare_parameter("warning_exit_threshold", 0.25);
        this->declare_parameter("danger_enter_threshold", 0.65);
        this->declare_parameter("danger_exit_threshold", 0.55);
        this->declare_parameter("unknown_enter_threshold", 0.72);
        this->declare_parameter("unknown_exit_threshold", 0.62);
        this->declare_parameter("safe_enter_threshold", 0.56);
        this->declare_parameter("safe_exit_threshold", 0.48);
    }

    void loadParameters() {
        grid_width_       = this->get_parameter("grid_width").as_double();
        grid_height_      = this->get_parameter("grid_height").as_double();
        grid_resolution_  = this->get_parameter("grid_resolution").as_double();
        // 自动居中：origin = -width/2, 确保船舶(~0,0)在栅格中心
        origin_x_         = -grid_width_ / 2.0;
        origin_y_         = -grid_height_ / 2.0;
        RCLCPP_INFO(this->get_logger(), "Grid: %.0fx%.0fm, res=%.1fm, origin=(%.0f,%.0f), cells=%dx%d",
            grid_width_, grid_height_, grid_resolution_, origin_x_, origin_y_,
            static_cast<int>(grid_width_/grid_resolution_), static_cast<int>(grid_height_/grid_resolution_));
        update_rate_      = this->get_parameter("update_rate").as_double();

        weather_       = static_cast<WeatherCondition>(this->get_parameter("weather_condition").as_int());
        sea_state_     = static_cast<SeaState>(this->get_parameter("sea_state").as_int());
        ambient_light_ = this->get_parameter("ambient_light").as_double();
        algorithm_level_ = this->get_parameter("algorithm_level").as_int();

        lidar_enabled_  = this->get_parameter("lidar_enabled").as_bool();
        radar_enabled_  = this->get_parameter("radar_enabled").as_bool();
        camera_enabled_ = this->get_parameter("camera_enabled").as_bool();

        prefer_scan_           = this->get_parameter("prefer_scan").as_bool();
        max_lidar_rate_        = this->get_parameter("max_lidar_rate").as_double();
        max_scan_rate_         = this->get_parameter("max_scan_rate").as_double();
        scan_fallback_timeout_ = this->get_parameter("scan_fallback_timeout").as_double();

        max_radar_rate_  = this->get_parameter("max_radar_rate").as_double();
        radar_max_range_ = this->get_parameter("radar_max_range").as_double();
        radar_fov_       = this->get_parameter("radar_fov").as_double();

        max_camera_rate_  = this->get_parameter("max_camera_rate").as_double();
        camera_max_range_ = this->get_parameter("camera_max_range").as_double();
        camera_fov_h_     = this->get_parameter("camera_fov_h").as_double();

        local_map_enabled_    = this->get_parameter("local_map_enabled").as_bool();
        local_map_forward_    = this->get_parameter("local_map_forward").as_double();
        local_map_backward_   = this->get_parameter("local_map_backward").as_double();
        local_map_half_width_ = this->get_parameter("local_map_half_width").as_double();
        local_map_resolution_ = this->get_parameter("local_map_resolution").as_double();
        local_map_frame_      = this->get_parameter("local_map_frame").as_string();
        local_map_radius_     = this->get_parameter("local_map_radius").as_double();

        use_temporal_stability_ = this->get_parameter("use_temporal_stability").as_bool();
        stability_weight_       = this->get_parameter("stability_weight").as_double();
        unknown_penalty_        = this->get_parameter("unknown_penalty").as_double();

        water_z_min_          = this->get_parameter("water_z_min").as_double();
        water_z_max_          = this->get_parameter("water_z_max").as_double();
        min_obstacle_height_  = this->get_parameter("min_obstacle_height").as_double();
        wave_bpa_discount_    = this->get_parameter("wave_bpa_discount").as_double();

        fusion_conflict_threshold_ = this->get_parameter("fusion_conflict_threshold").as_double();
        sensor_health_timeout_     = this->get_parameter("sensor_health_timeout").as_double();
        use_gps_imu_pose_          = this->get_parameter("use_gps_imu_pose").as_bool();
        gps_origin_auto_init_      = this->get_parameter("gps_origin_auto_init").as_bool();
        gps_origin_lat_            = this->get_parameter("gps_origin_lat").as_double();
        gps_origin_lon_            = this->get_parameter("gps_origin_lon").as_double();
        gps_origin_initialized_    = !gps_origin_auto_init_;

        physics_consistency_enabled_ = this->get_parameter("physics_consistency_enabled").as_bool();
        physics_smoothing_base_ = this->get_parameter("physics_smoothing_base").as_double();
        physics_persistence_gain_ = this->get_parameter("physics_persistence_gain").as_double();
        physics_unknown_rise_limit_ = this->get_parameter("physics_unknown_rise_limit").as_double();
        physics_conflict_unknown_gain_ = this->get_parameter("physics_conflict_unknown_gain").as_double();
        warning_enter_threshold_ = this->get_parameter("warning_enter_threshold").as_double();
        warning_exit_threshold_ = this->get_parameter("warning_exit_threshold").as_double();
        danger_enter_threshold_ = this->get_parameter("danger_enter_threshold").as_double();
        danger_exit_threshold_ = this->get_parameter("danger_exit_threshold").as_double();
        unknown_enter_threshold_ = this->get_parameter("unknown_enter_threshold").as_double();
        unknown_exit_threshold_ = this->get_parameter("unknown_exit_threshold").as_double();
        safe_enter_threshold_ = this->get_parameter("safe_enter_threshold").as_double();
        safe_exit_threshold_ = this->get_parameter("safe_exit_threshold").as_double();

        RCLCPP_INFO(this->get_logger(), "Wave filter: z_range=[%.1f, %.1f], min_height=%.1fm, discount=%.1f",
            water_z_min_, water_z_max_, min_obstacle_height_, wave_bpa_discount_);
        if (use_gps_imu_pose_) {
            if (gps_origin_initialized_) {
                RCLCPP_INFO(this->get_logger(),
                    "Pose source: GPS+IMU preferred, fixed GPS origin=(%.7f, %.7f)",
                    gps_origin_lat_, gps_origin_lon_);
            } else {
                RCLCPP_INFO(this->get_logger(),
                    "Pose source: GPS+IMU preferred, GPS origin auto-init on first NavSatFix");
            }
        } else {
            RCLCPP_WARN(this->get_logger(),
                "Pose source: TF only (GPS/IMU pose disabled)");
        }
        RCLCPP_INFO(this->get_logger(),
            "Physics consistency: %s, smooth=%.2f persist=%.2f unk_rise=%.2f conflict_gain=%.2f",
            physics_consistency_enabled_ ? "ON" : "OFF",
            physics_smoothing_base_, physics_persistence_gain_,
            physics_unknown_rise_limit_, physics_conflict_unknown_gain_);
    }

    // ============================================================
    // 初始化
    // ============================================================
    void initGridMaps() {
        // 每种传感器一张独立的栅格地图 (子地图)
        lidar_grid_ = std::make_unique<RiskGridMap>(
            grid_width_, grid_height_, grid_resolution_, origin_x_, origin_y_);
        radar_grid_ = std::make_unique<RiskGridMap>(
            grid_width_, grid_height_, grid_resolution_, origin_x_, origin_y_);
        camera_grid_ = std::make_unique<RiskGridMap>(
            grid_width_, grid_height_, grid_resolution_, origin_x_, origin_y_);
        // 融合输出地图
        fused_grid_ = std::make_unique<RiskGridMap>(
            grid_width_, grid_height_, grid_resolution_, origin_x_, origin_y_);
        fused_cell_state_.assign(fused_grid_->rows() * fused_grid_->cols(),
                                 static_cast<uint8_t>(FusedRiskState::SAFE));
    }

    void initSubscribers() {
        auto sensor_qos = rclcpp::SensorDataQoS();
        sensor_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        timer_group_  = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        pose_group_   = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

        rclcpp::SubscriptionOptions sensor_opts;
        sensor_opts.callback_group = sensor_group_;
        rclcpp::SubscriptionOptions pose_opts;
        pose_opts.callback_group = pose_group_;

        // ---- LiDAR ----
        if (lidar_enabled_) {
            lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                "lidar_points", sensor_qos,
                std::bind(&SensorFusionNode::lidarCallback, this, std::placeholders::_1),
                sensor_opts);
            scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
                "lidar_scan", sensor_qos,
                std::bind(&SensorFusionNode::scanCallback, this, std::placeholders::_1),
                sensor_opts);
        }

        // ---- 毫米波雷达 ----
        if (radar_enabled_) {
            radar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                "radar_points", sensor_qos,
                std::bind(&SensorFusionNode::radarCallback, this, std::placeholders::_1),
                sensor_opts);
        }

        // ---- 视觉相机 (接收检测结果，以PointCloud2格式表示检测目标位置) ----
        if (camera_enabled_) {
            camera_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                "camera_detections", sensor_qos,
                std::bind(&SensorFusionNode::cameraCallback, this, std::placeholders::_1),
                sensor_opts);
        }

        // ---- 船舶位置 (VRX 的 /wamv/pose 实际发布 TFMessage 类型) ----
        pose_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
            "wamv_pose", sensor_qos,
            std::bind(&SensorFusionNode::poseCallback, this, std::placeholders::_1),
            pose_opts);

        // ---- 船舶位置增强通道: GPS + IMU (动态航行时优先) ----
        if (use_gps_imu_pose_) {
            gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
                "wamv_gps", sensor_qos,
                std::bind(&SensorFusionNode::gpsCallback, this, std::placeholders::_1),
                pose_opts);
            imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
                "wamv_imu", sensor_qos,
                std::bind(&SensorFusionNode::imuCallback, this, std::placeholders::_1),
                pose_opts);
        }
    }

    void initPublishers() {
        // 融合栅格地图 (主输出)
        fused_grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/mass/risk_grid_map", 10);
        // 局部融合地图
        local_grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/mass/risk_grid_map_local", 10);
        // 各传感器子地图 (用于调试/对比分析)
        lidar_grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/mass/lidar_grid_map", 10);
        radar_grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/mass/radar_grid_map", 10);
        camera_grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/mass/camera_grid_map", 10);
        // 可视化
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/mass/risk_visualization", 10);
        // 融合统计
        stats_pub_ = this->create_publisher<std_msgs::msg::Float64>(
            "/mass/fusion_uncertainty", 10);
        // 传感器健康状态
        health_pub_ = this->create_publisher<std_msgs::msg::String>(
            "/mass/sensor_health", 10);
        // BPA栅格数据 (供可视化使用, 船舶周围50x50局部子集)
        bpa_grid_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
            "/mass/bpa_grid", 10);
    }

    void initTimers() {
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate_)),
            std::bind(&SensorFusionNode::fusionTimerCallback, this),
            timer_group_);
    }

    // ============================================================
    // 工具方法: 限速检查
    // ============================================================
    bool shouldSkip(std::atomic<double>& last_time, double max_rate) {
        if (max_rate <= 0.0) return false;
        double now = this->now().seconds();
        double min_dt = 1.0 / max_rate;
        if ((now - last_time.load()) < min_dt) return true;
        last_time.store(now);
        return false;
    }

    static bool endsWith(const std::string& text, const std::string& suffix) {
        if (suffix.size() > text.size()) return false;
        return std::equal(suffix.rbegin(), suffix.rend(), text.rbegin());
    }

    static bool isWorldLikeFrame(const std::string& frame_id) {
        return frame_id == "world" ||
               frame_id == "map" ||
               frame_id == "odom" ||
               frame_id.find("world") != std::string::npos;
    }

    // ============================================================
    // 获取当前车辆位姿（线程安全）
    // ============================================================
    void getVehiclePose(double& x, double& y, double& yaw) {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        x = vehicle_x_;
        y = vehicle_y_;
        yaw = vehicle_yaw_;
    }

    // ============================================================
    // 根据算法等级计算自适应BPA参数
    // ============================================================
    BPA adjustBPA(const BPA& bpa, double distance, SensorType sensor_type) {
        BPA result = bpa;

        if (algorithm_level_ >= 2) {
            SensorReliability rel;
            switch (sensor_type) {
                case SensorType::LIDAR:
                    rel = LiDARModel::computeReliability(distance, weather_, sea_state_);
                    break;
                case SensorType::RADAR:
                    rel = RadarModel::computeReliability(distance, weather_, sea_state_);
                    break;
                case SensorType::CAMERA:
                    rel = CameraModel::computeReliability(distance, weather_, sea_state_, ambient_light_);
                    break;
            }
            double overall = std::clamp(rel.overallReliability(), 0.0, 1.0);
            result.occupied *= overall;
            result.free *= overall;
            result.unknown = 1.0 - (result.occupied + result.free);
            result.normalize();
        }

        if (algorithm_level_ >= 3) {
            double sea_penalty = 0.05 * static_cast<int>(sea_state_);
            double extra_unknown = std::clamp(sea_penalty, 0.0, 0.5);
            result.unknown = std::min(1.0, result.unknown + extra_unknown * (1.0 - result.unknown));
            result.normalize();
        }

        return result;
    }

    BPA computeFreeBPA(double distance, SensorType sensor_type) {
        BPA free_bpa(0.0, 0.8, 0.2);

        if (algorithm_level_ >= 2) {
            SensorReliability rel;
            switch (sensor_type) {
                case SensorType::LIDAR:
                    rel = LiDARModel::computeReliability(distance, weather_, sea_state_);
                    break;
                case SensorType::RADAR:
                    rel = RadarModel::computeReliability(distance, weather_, sea_state_);
                    break;
                case SensorType::CAMERA:
                    rel = CameraModel::computeReliability(distance, weather_, sea_state_, ambient_light_);
                    break;
            }
            double overall = std::clamp(rel.overallReliability(), 0.0, 1.0);
            double free_conf = 0.6 + 0.3 * overall;
            free_conf -= 0.05 * static_cast<int>(sea_state_);
            free_conf = std::clamp(free_conf, 0.4, 0.95);
            free_bpa = BPA(0.0, free_conf, 1.0 - free_conf);
        }

        return free_bpa;
    }

    double environmentSeverity() const {
        double weather_severity = static_cast<double>(static_cast<int>(weather_)) / 5.0;
        double sea_severity = static_cast<double>(static_cast<int>(sea_state_)) / 6.0;
        return std::clamp(0.55 * weather_severity + 0.45 * sea_severity, 0.0, 1.0);
    }

    double estimateConflict(const std::vector<BPA>& bpas) const {
        if (bpas.size() < 2) return 0.0;
        double sum = 0.0;
        int pairs = 0;
        for (size_t i = 0; i < bpas.size(); ++i) {
            for (size_t j = i + 1; j < bpas.size(); ++j) {
                sum += DempsterShafer::conflictDegree(bpas[i], bpas[j]);
                pairs++;
            }
        }
        return (pairs > 0) ? (sum / static_cast<double>(pairs)) : 0.0;
    }

    BPA applyPhysicsConsistency(const BPA& measured, const BPA& previous, double dt, double conflict) const {
        if (!physics_consistency_enabled_) return measured;

        BPA out = measured;
        const double env = environmentSeverity();

        // 环境越恶劣，融合越保守，抑制warning区域高频抖动。
        double alpha = std::clamp(physics_smoothing_base_ - 0.12 * env, 0.08, 0.80);
        if (dt > 1.0) {
            alpha = std::min(0.85, alpha + 0.20 * std::min(2.0, dt - 1.0));
        }

        out.occupied = alpha * measured.occupied + (1.0 - alpha) * previous.occupied;
        out.free = alpha * measured.free + (1.0 - alpha) * previous.free;
        out.unknown = 1.0 - out.occupied - out.free;
        out.normalize();

        // 冲突高时提升unknown而不是在occupied/free之间跳变。
        if (conflict > fusion_conflict_threshold_) {
            double ratio = (conflict - fusion_conflict_threshold_) /
                           std::max(1e-6, 1.0 - fusion_conflict_threshold_);
            double gain = std::clamp(ratio * physics_conflict_unknown_gain_, 0.0, 0.6);
            out.occupied *= (1.0 - gain);
            out.free *= (1.0 - gain * 0.85);
            out.unknown = 1.0 - out.occupied - out.free;
            out.normalize();
        }

        // 静态障碍物先验：若历史已稳定占据，短时掉检不立即抹除。
        if (previous.occupied > danger_exit_threshold_ && out.occupied < previous.occupied) {
            double keep = physics_persistence_gain_ * (1.0 - 0.35 * env) *
                          std::exp(-0.6 * std::max(0.0, dt));
            keep = std::clamp(keep, 0.0, 0.95);
            out.occupied += keep * (previous.occupied - out.occupied);
            out.occupied = std::clamp(out.occupied, 0.0, 0.95);
            out.free = std::max(0.0, 1.0 - out.occupied - out.unknown);
            out.normalize();
        }

        // 控制unknown上升速度，避免warning/unknown区域来回闪烁。
        double unk_cap = previous.unknown + physics_unknown_rise_limit_ * (1.0 + 0.5 * env);
        if (out.unknown > unk_cap) {
            out.unknown = std::clamp(unk_cap, 0.0, 0.98);
            double rest = std::max(1e-6, 1.0 - out.unknown);
            double occ_free_sum = std::max(1e-6, out.occupied + out.free);
            out.occupied = rest * out.occupied / occ_free_sum;
            out.free = rest * out.free / occ_free_sum;
            out.normalize();
        }

        return out;
    }

    void setFusedCellState(GridCell& cell, const BPA& bpa, double current_time) {
        cell.bpa = bpa;
        cell.last_update_time = current_time;
        cell.update_count++;
        cell.history.push_back(cell.bpa);
        if (cell.history.size() > GridCell::MAX_HISTORY) {
            cell.history.erase(cell.history.begin());
        }
    }

    uint8_t classifyCellStateHysteresis(int index, const BPA& bpa) {
        uint8_t prev = static_cast<uint8_t>(FusedRiskState::SAFE);
        if (index >= 0 && index < static_cast<int>(fused_cell_state_.size())) {
            prev = fused_cell_state_[index];
        }

        bool is_unknown = (prev == static_cast<uint8_t>(FusedRiskState::UNKNOWN))
                          ? (bpa.unknown >= unknown_exit_threshold_)
                          : (bpa.unknown >= unknown_enter_threshold_);
        if (is_unknown) return static_cast<uint8_t>(FusedRiskState::UNKNOWN);

        bool is_danger = (prev == static_cast<uint8_t>(FusedRiskState::DANGER))
                         ? (bpa.occupied >= danger_exit_threshold_)
                         : (bpa.occupied >= danger_enter_threshold_);
        if (is_danger) return static_cast<uint8_t>(FusedRiskState::DANGER);

        bool is_safe = (prev == static_cast<uint8_t>(FusedRiskState::SAFE))
                       ? (bpa.free >= safe_exit_threshold_)
                       : (bpa.free >= safe_enter_threshold_);
        if (is_safe) return static_cast<uint8_t>(FusedRiskState::SAFE);

        bool is_warning = (prev == static_cast<uint8_t>(FusedRiskState::WARNING))
                          ? (bpa.occupied >= warning_exit_threshold_ &&
                             bpa.occupied < danger_enter_threshold_ &&
                             bpa.unknown < unknown_enter_threshold_)
                          : (bpa.occupied >= warning_enter_threshold_ &&
                             bpa.occupied < danger_enter_threshold_ &&
                             bpa.unknown < unknown_exit_threshold_);
        if (is_warning) return static_cast<uint8_t>(FusedRiskState::WARNING);

        return static_cast<uint8_t>(FusedRiskState::SAFE);
    }

    int8_t mapValueFromState(uint8_t state, const BPA& bpa) const {
        if (state == static_cast<uint8_t>(FusedRiskState::UNKNOWN)) {
            return -1;
        }

        double occ = bpa.occupied;
        if (state == static_cast<uint8_t>(FusedRiskState::DANGER)) {
            occ = std::max(occ, danger_exit_threshold_);
        } else if (state == static_cast<uint8_t>(FusedRiskState::WARNING)) {
            occ = std::clamp(std::max(occ, warning_exit_threshold_),
                             warning_exit_threshold_, danger_enter_threshold_ - 1e-3);
        } else {
            occ = std::min(occ, warning_exit_threshold_ - 0.01);
        }
        occ = std::clamp(occ, 0.0, 1.0);
        return static_cast<int8_t>(std::round(occ * 100.0));
    }

    // ============================================================
    // LiDAR 回调
    // ============================================================
    void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        if (shouldSkip(last_lidar_process_time_, max_lidar_rate_)) return;

        double now_time = this->now().seconds();
        // 如果 LaserScan 可用且偏好 scan，跳过 PointCloud2
        if (prefer_scan_ && scan_received_.load()) {
            double last_scan = last_scan_time_.load();
            if (scan_fallback_timeout_ <= 0.0 ||
                (last_scan > 0.0 && (now_time - last_scan) < scan_fallback_timeout_)) {
                return;
            }
        }

        double vx, vy, vyaw;
        getVehiclePose(vx, vy, vyaw);
        double cos_yaw = std::cos(vyaw);
        double sin_yaw = std::sin(vyaw);

        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::fromROSMsg(*msg, *cloud);

        size_t total = cloud->points.size();
        size_t max_pts = (algorithm_level_ >= 3) ? 4000 :
                         (algorithm_level_ == 2) ? 8000 : 20000;
        size_t stride = (total > max_pts && max_pts > 0) ? std::max<size_t>(1, total / max_pts) : 1;

        int wave_filtered = 0, obstacle_count = 0;

        for (size_t i = 0; i < total; i += stride) {
            const auto& pt = cloud->points[i];
            if (std::isnan(pt.x) || std::isnan(pt.y) || std::isnan(pt.z)) continue;
            if (std::isinf(pt.z)) continue;

            // 传感器坐标系 → 世界坐标系
            double world_x = vx + cos_yaw * pt.x - sin_yaw * pt.y;
            double world_y = vy + sin_yaw * pt.x + cos_yaw * pt.y;
            double world_z = pt.z;  // 点云z通常已经在世界坐标系
            double distance = std::sqrt(pt.x * pt.x + pt.y * pt.y);

            // ======= 波浪过滤核心逻辑 =======
            // 判断点是否在水面区域 (z 在 water_z_min ~ water_z_max 之间)
            bool is_water_surface = (world_z >= water_z_min_ && world_z <= water_z_max_);

            if (is_water_surface) {
                // 水面附近的点：标记为 free (不是障碍物，只是波浪)
                wave_filtered++;
                BPA free_bpa(0.0, 0.6, 0.4);  // 较高置信度标记为free
                lidar_grid_->updateRay(vx, vy, world_x, world_y, free_bpa, now_time, free_bpa);
                continue;
            }

            // 真正的障碍物 (高于水面)
            obstacle_count++;
            SensorObservation obs{world_x, world_y, world_z, distance,
                                  pt.intensity, std::min(1.0, pt.intensity / 100.0 + 0.5), true};

            BPA bpa = LiDARModel::observationToBPA(obs, weather_, sea_state_);
            bpa = adjustBPA(bpa, distance, SensorType::LIDAR);
            BPA free_bpa = computeFreeBPA(distance, SensorType::LIDAR);

            lidar_grid_->updateRay(vx, vy, world_x, world_y, bpa, now_time, free_bpa);
        }

        lidar_received_.store(true);
        last_lidar_stamp_.store(now_time);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "LiDAR PC: %zu pts, obstacles=%d, waves_filtered=%d", total, obstacle_count, wave_filtered);
    }

    // ============================================================
    // LaserScan 回调 (LiDAR 2D)
    // ============================================================
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        if (shouldSkip(last_scan_process_time_, max_scan_rate_)) return;

        // 当PointCloud2可用时，优先用它（有z信息做精确波浪过滤），跳过LaserScan
        if (!prefer_scan_ && lidar_received_.load()) {
            return;
        }

        double current_time = this->now().seconds();
        scan_received_.store(true);
        last_scan_time_.store(current_time);
        lidar_received_.store(true);
        last_lidar_stamp_.store(current_time);

        double vx, vy, vyaw;
        getVehiclePose(vx, vy, vyaw);

        size_t total = msg->ranges.size();
        size_t max_beams = (algorithm_level_ >= 3) ? 1200 :
                           (algorithm_level_ == 2)  ? 2000 : 4000;
        size_t stride = (total > max_beams && max_beams > 0) ? std::max<size_t>(1, total / max_beams) : 1;

        double cos_yaw = std::cos(vyaw);
        double sin_yaw = std::sin(vyaw);

        // VRX 16线LiDAR: 多数短距离回波是波浪反射
        // 策略: 短距离(< threshold)的回波大概率是波浪，降低其occupied BPA
        const double wave_range_threshold = 25.0;  // 25m内的回波极可能是波浪
        const double wave_range_soft = 60.0;       // 60m内的回波可能是波浪
        int wave_filtered = 0, obstacle_count = 0;

        for (size_t i = 0; i < total; i += stride) {
            float range = msg->ranges[i];
            if (!std::isfinite(range) || range < msg->range_min || range > msg->range_max) continue;

            double angle = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
            double lx = range * std::cos(angle);
            double ly = range * std::sin(angle);

            double world_x = vx + cos_yaw * lx - sin_yaw * ly;
            double world_y = vy + sin_yaw * lx + cos_yaw * ly;

            // ======= 波浪过滤 (LaserScan 无z信息，用距离启发式) =======
            // 在VRX的开阔水域中，波浪在近距离产生大量回波
            // 真正的障碍物(船只/浮标)通常比较远且体积大
            double wave_confidence;
            if (range < wave_range_threshold) {
                // 短距离: 极可能是波浪
                wave_confidence = 0.9;
            } else if (range < wave_range_soft) {
                // 中距离: 可能是波浪也可能是障碍物
                wave_confidence = 0.9 * (wave_range_soft - range) / (wave_range_soft - wave_range_threshold);
            } else {
                // 远距离: 可能是真障碍物
                wave_confidence = 0.0;
            }

            if (wave_confidence > 0.7) {
                // 高概率波浪: 标记为free而非occupied
                wave_filtered++;
                BPA free_bpa(0.0, 0.5 * wave_confidence, 1.0 - 0.5 * wave_confidence);
                lidar_grid_->updateRay(vx, vy, world_x, world_y, free_bpa, current_time, free_bpa);
            } else {
                // 可能是障碍物: 正常处理，但降低BPA置信度
                obstacle_count++;
                double discount = 1.0 - wave_confidence * wave_bpa_discount_;
                SensorObservation obs{world_x, world_y, 0.0, static_cast<double>(range),
                                      1.0, 0.9, true};

                BPA bpa = LiDARModel::observationToBPA(obs, weather_, sea_state_);
                bpa = adjustBPA(bpa, range, SensorType::LIDAR);
                // 应用波浪折扣: 降低occupied置信度
                bpa.occupied *= discount;
                bpa.unknown = 1.0 - bpa.occupied - bpa.free;
                bpa.normalize();

                BPA free_bpa = computeFreeBPA(range, SensorType::LIDAR);
                lidar_grid_->updateRay(vx, vy, world_x, world_y, bpa, current_time, free_bpa);
            }
        }

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "LaserScan: %zu beams, obstacles=%d, waves=%d", total, obstacle_count, wave_filtered);
    }

    // ============================================================
    // 毫米波雷达回调
    // ============================================================
    void radarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        if (shouldSkip(last_radar_process_time_, max_radar_rate_)) return;

        double now_time = this->now().seconds();
        double vx, vy, vyaw;
        getVehiclePose(vx, vy, vyaw);

        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::fromROSMsg(*msg, *cloud);

        double cos_yaw = std::cos(vyaw);
        double sin_yaw = std::sin(vyaw);

        size_t total = cloud->points.size();
        // 雷达点通常较少，不需要大幅降采样
        size_t max_pts = (algorithm_level_ >= 3) ? 2000 : 5000;
        size_t stride = (total > max_pts && max_pts > 0) ? std::max<size_t>(1, total / max_pts) : 1;

        for (size_t i = 0; i < total; i += stride) {
            const auto& pt = cloud->points[i];
            if (std::isnan(pt.x) || std::isnan(pt.y)) continue;

            // 雷达数据通常在传感器坐标系，需要转换到世界坐标
            double world_x = vx + cos_yaw * pt.x - sin_yaw * pt.y;
            double world_y = vy + sin_yaw * pt.x + cos_yaw * pt.y;
            double distance = std::sqrt(pt.x * pt.x + pt.y * pt.y);

            // 检查是否在雷达FOV内
            double angle_deg = std::abs(std::atan2(pt.y, pt.x) * 180.0 / M_PI);
            if (angle_deg > radar_fov_ / 2.0) continue;
            if (distance > radar_max_range_) continue;

            SensorObservation obs{world_x, world_y, pt.z, distance,
                                  pt.intensity,
                                  std::min(1.0, pt.intensity / 50.0 + 0.6),
                                  true};

            BPA bpa = RadarModel::observationToBPA(obs, weather_, sea_state_);
            bpa = adjustBPA(bpa, distance, SensorType::RADAR);
            BPA free_bpa = computeFreeBPA(distance, SensorType::RADAR);

            radar_grid_->updateRay(vx, vy, world_x, world_y, bpa, now_time, free_bpa);
        }

        radar_received_.store(true);
        last_radar_stamp_.store(now_time);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "Radar: %zu pts (stride %zu)", total, stride);
    }

    // ============================================================
    // 视觉相机回调 (以PointCloud2接收检测框中心投影点)
    // ============================================================
    void cameraCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        if (shouldSkip(last_camera_process_time_, max_camera_rate_)) return;

        double now_time = this->now().seconds();
        double vx, vy, vyaw;
        getVehiclePose(vx, vy, vyaw);

        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::fromROSMsg(*msg, *cloud);

        double cos_yaw = std::cos(vyaw);
        double sin_yaw = std::sin(vyaw);

        for (const auto& pt : cloud->points) {
            if (std::isnan(pt.x) || std::isnan(pt.y)) continue;

            double world_x = vx + cos_yaw * pt.x - sin_yaw * pt.y;
            double world_y = vy + sin_yaw * pt.x + cos_yaw * pt.y;
            double distance = std::sqrt(pt.x * pt.x + pt.y * pt.y);

            if (distance > camera_max_range_) continue;

            // 检查是否在相机水平FOV内
            double angle_deg = std::abs(std::atan2(pt.y, pt.x) * 180.0 / M_PI);
            if (angle_deg > camera_fov_h_ / 2.0) continue;

            // 相机检测置信度来自 intensity 字段 (由检测网络输出)
            double conf = std::clamp(static_cast<double>(pt.intensity) / 100.0, 0.1, 1.0);

            SensorObservation obs{world_x, world_y, pt.z, distance,
                                  pt.intensity, conf, true};

            BPA bpa = CameraModel::observationToBPA(obs, weather_, sea_state_, ambient_light_);
            bpa = adjustBPA(bpa, distance, SensorType::CAMERA);
            BPA free_bpa = computeFreeBPA(distance, SensorType::CAMERA);

            camera_grid_->updateRay(vx, vy, world_x, world_y, bpa, now_time, free_bpa);
        }

        camera_received_.store(true);
        last_camera_stamp_.store(now_time);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "Camera: %zu detections", cloud->points.size());
    }

    // ============================================================
    // 船舶位姿回调
    // ============================================================
    void poseCallback(const tf2_msgs::msg::TFMessage::SharedPtr msg) {
        bool need_tf_xy = (!use_gps_imu_pose_) || (!gps_pose_received_.load());
        bool need_tf_yaw = (!use_gps_imu_pose_) || (!imu_yaw_received_.load());
        if (!need_tf_xy && !need_tf_yaw) {
            return;
        }

        for (const auto& tf : msg->transforms) {
            const auto& parent = tf.header.frame_id;
            const auto& child = tf.child_frame_id;

            // 仅使用 world/map/odom -> *base_link 的变换，避免把传感器外参误当作船位。
            if (!endsWith(child, "base_link")) continue;
            if (!isWorldLikeFrame(parent)) continue;

            std::lock_guard<std::mutex> lock(pose_mutex_);
            if (need_tf_xy) {
                vehicle_x_ = tf.transform.translation.x;
                vehicle_y_ = tf.transform.translation.y;
            }
            if (need_tf_yaw) {
                const double x = tf.transform.rotation.x;
                const double y = tf.transform.rotation.y;
                const double z = tf.transform.rotation.z;
                const double w = tf.transform.rotation.w;
                vehicle_yaw_ = std::atan2(
                    2.0 * (w * z + x * y),
                    1.0 - 2.0 * (y * y + z * z));
            }
            pose_received_ = true;
            return;
        }
    }

    // ============================================================
    // GPS回调: 将WGS84转换到局部ENU (m)
    // ============================================================
    void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
        const double lat = msg->latitude;
        const double lon = msg->longitude;
        if (!std::isfinite(lat) || !std::isfinite(lon)) return;

        std::lock_guard<std::mutex> lock(pose_mutex_);
        if (!gps_origin_initialized_) {
            gps_origin_lat_ = lat;
            gps_origin_lon_ = lon;
            gps_origin_initialized_ = true;
            RCLCPP_INFO(this->get_logger(),
                "GPS origin initialized: lat=%.7f lon=%.7f",
                gps_origin_lat_, gps_origin_lon_);
        }

        constexpr double kEarthRadius = 6378137.0;
        const double lat_rad = lat * M_PI / 180.0;
        const double lon_rad = lon * M_PI / 180.0;
        const double lat0_rad = gps_origin_lat_ * M_PI / 180.0;
        const double lon0_rad = gps_origin_lon_ * M_PI / 180.0;

        vehicle_x_ = (lon_rad - lon0_rad) * std::cos(0.5 * (lat_rad + lat0_rad)) * kEarthRadius;
        vehicle_y_ = (lat_rad - lat0_rad) * kEarthRadius;
        gps_pose_received_.store(true);
        pose_received_ = true;
    }

    // ============================================================
    // IMU回调: 提取航向角
    // ============================================================
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
        const double x = msg->orientation.x;
        const double y = msg->orientation.y;
        const double z = msg->orientation.z;
        const double w = msg->orientation.w;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(w)) return;

        std::lock_guard<std::mutex> lock(pose_mutex_);
        vehicle_yaw_ = std::atan2(
            2.0 * (w * z + x * y),
            1.0 - 2.0 * (y * y + z * z));
        imu_yaw_received_.store(true);
        pose_received_ = true;
    }

    // ============================================================
    // 核心融合定时器: 逐栅格多源D-S融合
    // ============================================================
    void fusionTimerCallback() {
        // 至少一个传感器接收到数据才开始融合
        bool any_received = lidar_received_.load() || radar_received_.load() || camera_received_.load();
        if (!any_received) return;

        // 防止重入
        if (fusion_running_.exchange(true)) return;

        double current_time = this->now().seconds();

        // 1. 各子地图全局时间衰减
        if (lidar_enabled_)  lidar_grid_->applyGlobalDecay(current_time, 0.05);
        if (radar_enabled_)  radar_grid_->applyGlobalDecay(current_time, 0.05);
        if (camera_enabled_) camera_grid_->applyGlobalDecay(current_time, 0.05);

        // 2. 逐栅格 D-S 自适应冲突消解融合
        performPerCellFusion(current_time);

        // 3. 发布融合地图
        publishFusedGridMap(current_time);

        // 4. 发布各传感器子地图 (用于调试)
        publishSensorGridMap(lidar_grid_.get(), lidar_grid_pub_, "world");
        publishSensorGridMap(radar_grid_.get(), radar_grid_pub_, "world");
        publishSensorGridMap(camera_grid_.get(), camera_grid_pub_, "world");

        // 5. 局部地图
        if (local_map_enabled_) {
            publishLocalGridMap();
        }

        // 6. 可视化
        publishVisualization();

        // 7. 传感器健康监控
        publishSensorHealth(current_time);

        // 8. 发布BPA栅格 (可视化)
        publishLocalBPAGrid();

        fusion_running_.store(false);
    }

    // ============================================================
    // 逐栅格多源 Dempster-Shafer 自适应融合
    // ============================================================
    void performPerCellFusion(double current_time) {
        int rows = fused_grid_->rows();
        int cols = fused_grid_->cols();
        int total_cells = rows * cols;

        // 判断各传感器当前是否"活跃"
        bool lidar_active  = lidar_enabled_  && lidar_received_.load() &&
                             (current_time - last_lidar_stamp_.load()) < sensor_health_timeout_;
        bool radar_active  = radar_enabled_  && radar_received_.load() &&
                             (current_time - last_radar_stamp_.load()) < sensor_health_timeout_;
        bool camera_active = camera_enabled_ && camera_received_.load() &&
                             (current_time - last_camera_stamp_.load()) < sensor_health_timeout_;

        // 计算各传感器的全局可信度 (受天气/海况影响)
        SensorReliability lidar_rel, radar_rel, camera_rel;
        double ref_dist = 50.0;
        if (lidar_active) {
            lidar_rel = LiDARModel::computeReliability(ref_dist, weather_, sea_state_);
        }
        if (radar_active) {
            radar_rel = RadarModel::computeReliability(ref_dist, weather_, sea_state_);
        }
        if (camera_active) {
            camera_rel = CameraModel::computeReliability(ref_dist, weather_, sea_state_, ambient_light_);
        }

        // ====== 关键优化: 逐锁快照, 避免同时持有多把锁 ======
        // 分别对每个传感器子地图做快照 (BPA + update_count), 然后释放锁
        // 这样传感器回调不会被阻塞太久

        struct CellSnapshot {
            BPA bpa;
            int update_count = 0;
        };

        std::vector<CellSnapshot> lidar_snap, radar_snap, camera_snap;

        if (lidar_active) {
            lidar_snap.resize(total_cells);
            auto lock = lidar_grid_->acquireLock();
            for (int i = 0; i < total_cells; ++i) {
                const auto& c = lidar_grid_->getCell(i / cols, i % cols);
                lidar_snap[i].bpa = c.bpa;
                lidar_snap[i].update_count = c.update_count;
            }
        }

        if (radar_active) {
            radar_snap.resize(total_cells);
            auto lock = radar_grid_->acquireLock();
            for (int i = 0; i < total_cells; ++i) {
                const auto& c = radar_grid_->getCell(i / cols, i % cols);
                radar_snap[i].bpa = c.bpa;
                radar_snap[i].update_count = c.update_count;
            }
        }

        if (camera_active) {
            camera_snap.resize(total_cells);
            auto lock = camera_grid_->acquireLock();
            for (int i = 0; i < total_cells; ++i) {
                const auto& c = camera_grid_->getCell(i / cols, i % cols);
                camera_snap[i].bpa = c.bpa;
                camera_snap[i].update_count = c.update_count;
            }
        }

        // ====== 无锁融合: 基于快照做 D-S 融合 ======
        double total_uncertainty = 0.0;
        int cell_count = 0;
        int raw_warning_count = 0;
        int stable_warning_count = 0;
        int raw_unknown_count = 0;
        int stable_unknown_count = 0;

        auto fused_lock = fused_grid_->acquireLock();

        for (int i = 0; i < total_cells; ++i) {
            int r = i / cols;
            int c = i % cols;

            std::vector<BPA> bpas;
            std::vector<SensorReliability> rels;

            if (lidar_active && lidar_snap[i].update_count > 0 && lidar_snap[i].bpa.unknown < 0.99) {
                bpas.push_back(lidar_snap[i].bpa);
                rels.push_back(lidar_rel);
            }
            if (radar_active && radar_snap[i].update_count > 0 && radar_snap[i].bpa.unknown < 0.99) {
                bpas.push_back(radar_snap[i].bpa);
                rels.push_back(radar_rel);
            }
            if (camera_active && camera_snap[i].update_count > 0 && camera_snap[i].bpa.unknown < 0.99) {
                bpas.push_back(camera_snap[i].bpa);
                rels.push_back(camera_rel);
            }

            GridCell& fused_cell = fused_grid_->getCell(r, c);
            BPA previous = fused_cell.bpa;
            double dt = current_time - fused_cell.last_update_time;
            BPA raw_bpa;
            if (bpas.empty()) {
                if (dt > 0.5 && fused_cell.last_update_time > 0) {
                    raw_bpa = EvidenceDecay::temporalDecay(fused_cell.bpa, dt, 0.1);
                } else {
                    raw_bpa = fused_cell.bpa;
                }
            } else if (bpas.size() == 1) {
                raw_bpa = bpas[0];
            } else {
                raw_bpa = DempsterShafer::adaptiveFusion(bpas, rels);
            }

            double conflict = estimateConflict(bpas);
            BPA stable_bpa = applyPhysicsConsistency(raw_bpa, previous, dt, conflict);
            setFusedCellState(fused_cell, stable_bpa, current_time);
            if (i < static_cast<int>(fused_cell_state_.size())) {
                fused_cell_state_[i] = classifyCellStateHysteresis(i, stable_bpa);
            }

            if (raw_bpa.unknown >= unknown_enter_threshold_) raw_unknown_count++;
            if (raw_bpa.unknown < unknown_enter_threshold_
                && raw_bpa.occupied >= warning_enter_threshold_
                && raw_bpa.occupied < danger_enter_threshold_) {
                raw_warning_count++;
            }

            uint8_t state = (i < static_cast<int>(fused_cell_state_.size()))
                            ? fused_cell_state_[i]
                            : classifyCellStateHysteresis(i, stable_bpa);
            if (state == static_cast<uint8_t>(FusedRiskState::UNKNOWN)) {
                stable_unknown_count++;
            } else if (state == static_cast<uint8_t>(FusedRiskState::WARNING)) {
                stable_warning_count++;
            }

            total_uncertainty += fused_cell.bpa.uncertainty();
            cell_count++;
        }

        // 发布不确定性统计
        auto stats_msg = std::make_unique<std_msgs::msg::Float64>();
        stats_msg->data = (cell_count > 0) ? total_uncertainty / cell_count : 1.0;
        stats_pub_->publish(std::move(stats_msg));

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "Stability(raw->stable): warning %d->%d, unknown %d->%d",
            raw_warning_count, stable_warning_count, raw_unknown_count, stable_unknown_count);
    }

    // ============================================================
    // 发布融合栅格地图
    // ============================================================
    void publishFusedGridMap(double /*current_time*/) {
        auto grid_msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        grid_msg->header.stamp = this->now();
        grid_msg->header.frame_id = "world";
        grid_msg->info.resolution = fused_grid_->resolution();
        grid_msg->info.width = fused_grid_->cols();
        grid_msg->info.height = fused_grid_->rows();
        grid_msg->info.origin.position.x = fused_grid_->originX();
        grid_msg->info.origin.position.y = fused_grid_->originY();

        int total = fused_grid_->rows() * fused_grid_->cols();
        grid_msg->data.resize(total);

        auto lock = fused_grid_->acquireLock();
        for (int r = 0; r < fused_grid_->rows(); ++r) {
            for (int c = 0; c < fused_grid_->cols(); ++c) {
                const int idx = r * fused_grid_->cols() + c;
                const GridCell& cell = fused_grid_->getCell(r, c);
                uint8_t state = (idx < static_cast<int>(fused_cell_state_.size()))
                                ? fused_cell_state_[idx]
                                : static_cast<uint8_t>(FusedRiskState::SAFE);
                grid_msg->data[idx] = mapValueFromState(state, cell.bpa);
            }
        }

        fused_grid_pub_->publish(std::move(grid_msg));

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "Published fused risk grid map (%dx%d)", fused_grid_->cols(), fused_grid_->rows());
    }

    // ============================================================
    // 发布传感器子地图 (通用方法)
    // ============================================================
    void publishSensorGridMap(const RiskGridMap* grid,
                              rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr& pub,
                              const std::string& frame_id) {
        auto grid_msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        grid_msg->header.stamp = this->now();
        grid_msg->header.frame_id = frame_id;
        grid_msg->info.resolution = grid->resolution();
        grid_msg->info.width = grid->cols();
        grid_msg->info.height = grid->rows();
        grid_msg->info.origin.position.x = grid->originX();
        grid_msg->info.origin.position.y = grid->originY();

        int total = grid->rows() * grid->cols();
        grid_msg->data.resize(total);

        auto lock = grid->acquireLock();
        for (int r = 0; r < grid->rows(); ++r) {
            for (int c = 0; c < grid->cols(); ++c) {
                const GridCell& cell = grid->getCell(r, c);
                int8_t value = (cell.bpa.unknown > 0.7) ? -1 :
                               static_cast<int8_t>(cell.bpa.occupied * 100);
                grid_msg->data[r * grid->cols() + c] = value;
            }
        }

        pub->publish(std::move(grid_msg));
    }

    // ============================================================
    // 发布局部融合地图 (基于融合地图裁剪)
    // ============================================================
    void publishLocalGridMap() {
        double resolution = (local_map_resolution_ > 0.0) ? local_map_resolution_ : fused_grid_->resolution();
        double forward   = std::max(0.1, local_map_forward_);
        double backward  = std::max(0.0, local_map_backward_);
        double half_width = std::max(1.0, local_map_half_width_);
        int cols = static_cast<int>(std::ceil((forward + backward) / resolution));
        int rows = static_cast<int>(std::ceil((2.0 * half_width) / resolution));

        auto grid_msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        grid_msg->header.stamp = this->now();
        grid_msg->header.frame_id = local_map_frame_;
        grid_msg->info.resolution = resolution;
        grid_msg->info.width  = static_cast<uint32_t>(cols);
        grid_msg->info.height = static_cast<uint32_t>(rows);
        grid_msg->info.origin.position.x = -backward;
        grid_msg->info.origin.position.y = -half_width;
        grid_msg->info.origin.orientation.w = 1.0;
        grid_msg->data.resize(rows * cols);

        double vx, vy, vyaw;
        getVehiclePose(vx, vy, vyaw);
        double cos_yaw = std::cos(vyaw);
        double sin_yaw = std::sin(vyaw);

        auto lock = fused_grid_->acquireLock();
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                double local_x = -backward + (c + 0.5) * resolution;
                double local_y = (r + 0.5) * resolution - half_width;

                double radius = local_map_radius_;
                if (radius > 0.0) {
                    double dist = std::sqrt(local_x * local_x + local_y * local_y);
                    if (dist > radius) {
                        grid_msg->data[r * cols + c] = -1;
                        continue;
                    }
                }

                double world_x = vx + cos_yaw * local_x - sin_yaw * local_y;
                double world_y = vy + sin_yaw * local_x + cos_yaw * local_y;

                int gr, gc;
                int8_t value = -1;
                if (fused_grid_->worldToGrid(world_x, world_y, gr, gc)) {
                    const GridCell& cell = fused_grid_->getCell(gr, gc);
                    const int idx = gr * fused_grid_->cols() + gc;
                    const uint8_t state = (idx < static_cast<int>(fused_cell_state_.size()))
                                          ? fused_cell_state_[idx]
                                          : classifyCellStateHysteresis(idx, cell.bpa);

                    if (state == static_cast<uint8_t>(FusedRiskState::UNKNOWN)) {
                        value = -1;
                    } else {
                        double occ = cell.bpa.occupied;
                        if (state == static_cast<uint8_t>(FusedRiskState::DANGER)) {
                            occ = std::max(occ, danger_exit_threshold_);
                        } else if (state == static_cast<uint8_t>(FusedRiskState::WARNING)) {
                            occ = std::max(occ, warning_exit_threshold_);
                        } else {
                            occ = std::min(occ, warning_exit_threshold_ - 0.01);
                        }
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

        local_grid_pub_->publish(std::move(grid_msg));
    }

    // ============================================================
    // 传感器健康状态监控
    // ============================================================
    void publishSensorHealth(double current_time) {
        auto msg = std::make_unique<std_msgs::msg::String>();

        auto status = [&](const char* name, bool enabled, bool received,
                          double last_stamp, const SensorReliability& rel) -> std::string {
            if (!enabled) return std::string(name) + ":DISABLED";
            if (!received) return std::string(name) + ":NO_DATA";
            double dt = current_time - last_stamp;
            std::string health = (dt < sensor_health_timeout_) ? "OK" : "TIMEOUT";
            char buf[128];
            snprintf(buf, sizeof(buf), "%s:%s(%.1fs,rel=%.2f)", name, health.c_str(),
                     dt, rel.overallReliability());
            return std::string(buf);
        };

        double ref_dist = 50.0;
        SensorReliability lr = LiDARModel::computeReliability(ref_dist, weather_, sea_state_);
        SensorReliability rr = RadarModel::computeReliability(ref_dist, weather_, sea_state_);
        SensorReliability cr = CameraModel::computeReliability(ref_dist, weather_, sea_state_, ambient_light_);

        std::string s;
        s += status("LiDAR", lidar_enabled_, lidar_received_.load(), last_lidar_stamp_.load(), lr);
        s += " | ";
        s += status("Radar", radar_enabled_, radar_received_.load(), last_radar_stamp_.load(), rr);
        s += " | ";
        s += status("Camera", camera_enabled_, camera_received_.load(), last_camera_stamp_.load(), cr);

        char env_buf[128];
        snprintf(env_buf, sizeof(env_buf), " | Env: weather=%d sea=%d light=%.1f",
                 static_cast<int>(weather_), static_cast<int>(sea_state_), ambient_light_);
        s += env_buf;
        if (use_gps_imu_pose_) {
            const char* pose_src = "TF_FALLBACK";
            const bool has_gps = gps_pose_received_.load();
            const bool has_imu = imu_yaw_received_.load();
            if (has_gps && has_imu) pose_src = "GPS+IMU";
            else if (has_gps) pose_src = "GPS+TF_YAW";
            else if (has_imu) pose_src = "TF_XY+IMU";
            s += " | Pose:";
            s += pose_src;
        } else {
            s += " | Pose:TF";
        }

        msg->data = s;
        health_pub_->publish(std::move(msg));

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
            "Sensor health: %s", s.c_str());
    }

    // ============================================================
    // 发布局部BPA栅格 (供Python中文可视化使用)
    // 提取船舶周围 100m x 100m 区域, 50x50=2500个栅格
    // ============================================================
    void publishLocalBPAGrid() {
        double vx, vy, vyaw;
        getVehiclePose(vx, vy, vyaw);

        const int viz_cells = 50;
        const double viz_size = 100.0;
        const double viz_res = viz_size / viz_cells;  // 2.0m

        double local_ox = vx - viz_size / 2.0;
        double local_oy = vy - viz_size / 2.0;

        auto msg = std::make_unique<std_msgs::msg::Float32MultiArray>();

        const int header_size = 8;
        msg->data.resize(header_size + viz_cells * viz_cells * 3);

        msg->data[0] = static_cast<float>(viz_cells);
        msg->data[1] = static_cast<float>(viz_cells);
        msg->data[2] = static_cast<float>(viz_res);
        msg->data[3] = static_cast<float>(local_ox);
        msg->data[4] = static_cast<float>(local_oy);
        msg->data[5] = static_cast<float>(vx);
        msg->data[6] = static_cast<float>(vy);
        msg->data[7] = static_cast<float>(vyaw);

        auto lock = fused_grid_->acquireLock();

        for (int r = 0; r < viz_cells; ++r) {
            for (int c = 0; c < viz_cells; ++c) {
                double world_x = local_ox + (c + 0.5) * viz_res;
                double world_y = local_oy + (r + 0.5) * viz_res;

                int gr, gc;
                float occ = 0.0f, free_val = 0.0f, unk = 1.0f;

                if (fused_grid_->worldToGrid(world_x, world_y, gr, gc)) {
                    const auto& cell = fused_grid_->getCell(gr, gc);
                    occ = static_cast<float>(cell.bpa.occupied);
                    free_val = static_cast<float>(cell.bpa.free);
                    unk = static_cast<float>(cell.bpa.unknown);
                    const int idx = gr * fused_grid_->cols() + gc;
                    const uint8_t state = (idx < static_cast<int>(fused_cell_state_.size()))
                                          ? fused_cell_state_[idx]
                                          : classifyCellStateHysteresis(idx, cell.bpa);
                    if (state == static_cast<uint8_t>(FusedRiskState::UNKNOWN)) {
                        unk = std::max(unk, static_cast<float>(unknown_exit_threshold_ + 0.02));
                    } else if (state == static_cast<uint8_t>(FusedRiskState::DANGER)) {
                        occ = std::max(occ, static_cast<float>(danger_exit_threshold_));
                    } else if (state == static_cast<uint8_t>(FusedRiskState::WARNING)) {
                        occ = std::max(occ, static_cast<float>(warning_exit_threshold_));
                        free_val = std::min(free_val, static_cast<float>(safe_enter_threshold_ - 0.01));
                    } else {
                        free_val = std::max(free_val, static_cast<float>(safe_exit_threshold_));
                    }

                    float sum = occ + free_val + unk;
                    if (sum > 1e-6f) {
                        occ /= sum;
                        free_val /= sum;
                        unk /= sum;
                    }
                }

                int idx = header_size + (r * viz_cells + c) * 3;
                msg->data[idx + 0] = occ;
                msg->data[idx + 1] = free_val;
                msg->data[idx + 2] = unk;
            }
        }

        bpa_grid_pub_->publish(std::move(msg));
    }

    // ============================================================
    // 可视化
    // ============================================================
    void publishVisualization() {
        auto markers = std::make_unique<visualization_msgs::msg::MarkerArray>();

        // 注意: getHighRiskCells / getUncertainCells 内部自带 lock_guard,
        //       此处不能再 acquireLock, 否则同一线程对非递归 mutex 二次加锁 → 死锁!

        // 高风险区域标记 (红色)
        auto high_risk = fused_grid_->getHighRiskCells(0.7);
        {
            visualization_msgs::msg::Marker m;
            m.header.frame_id = "world";
            m.header.stamp = this->now();
            m.ns = "high_risk";
            m.id = 0;
            m.type = visualization_msgs::msg::Marker::POINTS;
            m.action = visualization_msgs::msg::Marker::ADD;
            m.scale.x = fused_grid_->resolution();
            m.scale.y = fused_grid_->resolution();
            m.color.r = 1.0; m.color.a = 0.8;
            for (const auto& pos : high_risk) {
                geometry_msgs::msg::Point p;
                p.x = pos.x(); p.y = pos.y(); p.z = 0.5;
                m.points.push_back(p);
            }
            markers->markers.push_back(m);
        }

        // 未知区域标记 (灰色)
        auto uncertain = fused_grid_->getUncertainCells(0.7);
        {
            visualization_msgs::msg::Marker m;
            m.header.frame_id = "world";
            m.header.stamp = this->now();
            m.ns = "uncertain";
            m.id = 1;
            m.type = visualization_msgs::msg::Marker::POINTS;
            m.action = visualization_msgs::msg::Marker::ADD;
            m.scale.x = fused_grid_->resolution();
            m.scale.y = fused_grid_->resolution();
            m.color.r = 0.5; m.color.g = 0.5; m.color.b = 0.5; m.color.a = 0.5;
            for (const auto& pos : uncertain) {
                geometry_msgs::msg::Point p;
                p.x = pos.x(); p.y = pos.y(); p.z = 0.1;
                m.points.push_back(p);
            }
            markers->markers.push_back(m);
        }

        marker_pub_->publish(std::move(markers));
    }

    // ============================================================
    // 成员变量
    // ============================================================

    // --- 参数 ---
    double grid_width_, grid_height_, grid_resolution_;
    double origin_x_, origin_y_;
    double update_rate_;

    WeatherCondition weather_;
    SeaState sea_state_;
    double ambient_light_ = 1.0;
    int algorithm_level_ = 3;

    bool lidar_enabled_  = true;
    bool radar_enabled_  = true;
    bool camera_enabled_ = true;

    bool prefer_scan_ = true;
    double max_lidar_rate_ = 5.0;
    double max_scan_rate_  = 5.0;
    double scan_fallback_timeout_ = 1.0;

    double max_radar_rate_  = 10.0;
    double radar_max_range_ = 200.0;
    double radar_fov_       = 120.0;

    double max_camera_rate_  = 5.0;
    double camera_max_range_ = 300.0;
    double camera_fov_h_     = 90.0;

    bool   local_map_enabled_    = true;
    double local_map_forward_    = 120.0;
    double local_map_backward_   = 0.0;
    double local_map_half_width_ = 40.0;
    double local_map_resolution_ = 1.0;
    std::string local_map_frame_ = "wamv/base_link";
    double local_map_radius_     = 120.0;

    bool   use_temporal_stability_ = true;
    double stability_weight_       = 0.3;
    double unknown_penalty_        = 0.15;

    double water_z_min_          = -0.5;
    double water_z_max_          = 1.5;
    double min_obstacle_height_  = 0.8;
    double wave_bpa_discount_    = 0.3;

    double fusion_conflict_threshold_ = 0.3;
    double sensor_health_timeout_     = 3.0;
    bool   use_gps_imu_pose_          = true;
    bool   gps_origin_auto_init_      = true;
    bool   gps_origin_initialized_    = false;
    double gps_origin_lat_            = 0.0;
    double gps_origin_lon_            = 0.0;
    bool   physics_consistency_enabled_ = true;
    double physics_smoothing_base_ = 0.28;
    double physics_persistence_gain_ = 0.55;
    double physics_unknown_rise_limit_ = 0.08;
    double physics_conflict_unknown_gain_ = 0.35;
    double warning_enter_threshold_ = 0.35;
    double warning_exit_threshold_ = 0.25;
    double danger_enter_threshold_ = 0.65;
    double danger_exit_threshold_ = 0.55;
    double unknown_enter_threshold_ = 0.72;
    double unknown_exit_threshold_ = 0.62;
    double safe_enter_threshold_ = 0.56;
    double safe_exit_threshold_ = 0.48;
    std::vector<uint8_t> fused_cell_state_;

    // --- 栅格地图 ---
    std::unique_ptr<RiskGridMap> lidar_grid_;   // LiDAR 子地图
    std::unique_ptr<RiskGridMap> radar_grid_;   // 雷达子地图
    std::unique_ptr<RiskGridMap> camera_grid_;  // 相机子地图
    std::unique_ptr<RiskGridMap> fused_grid_;   // 融合输出地图

    // --- 车辆位姿 ---
    std::mutex pose_mutex_;
    double vehicle_x_ = 0.0;
    double vehicle_y_ = 0.0;
    double vehicle_yaw_ = 0.0;

    // --- 传感器状态 ---
    std::atomic<bool>   fusion_running_{false};
    std::atomic<bool>   lidar_received_{false};
    std::atomic<bool>   scan_received_{false};
    std::atomic<bool>   radar_received_{false};
    std::atomic<bool>   camera_received_{false};
    std::atomic<double> last_lidar_stamp_{0.0};
    std::atomic<double> last_radar_stamp_{0.0};
    std::atomic<double> last_camera_stamp_{0.0};
    std::atomic<double> last_scan_time_{-1.0};
    std::atomic<double> last_lidar_process_time_{-1.0};
    std::atomic<double> last_scan_process_time_{-1.0};
    std::atomic<double> last_radar_process_time_{-1.0};
    std::atomic<double> last_camera_process_time_{-1.0};

    // --- 订阅者 ---
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr   scan_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr radar_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr camera_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr pose_sub_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    bool pose_received_ = false;
    std::atomic<bool> gps_pose_received_{false};
    std::atomic<bool> imu_yaw_received_{false};

    // --- 发布者 ---
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr fused_grid_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr local_grid_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr lidar_grid_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr radar_grid_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr camera_grid_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr stats_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr  health_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr bpa_grid_pub_;

    // --- 定时器 / 回调组 ---
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::CallbackGroup::SharedPtr sensor_group_;
    rclcpp::CallbackGroup::SharedPtr timer_group_;
    rclcpp::CallbackGroup::SharedPtr pose_group_;
};


int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SensorFusionNode>();
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
    exec.add_node(node);
    exec.spin();
    rclcpp::shutdown();
    return 0;
}
