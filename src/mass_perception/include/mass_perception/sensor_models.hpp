/**
 * @file sensor_models.hpp
 * @brief Multi-Sensor Degradation and Reliability Models
 * 
 * 多源传感器退化与可信度建模
 * - LiDAR传感器模型
 * - 毫米波雷达模型
 * - 视觉相机模型
 * 
 * @author Song Zihao
 * @date 2025-01
 */

#ifndef MASS_PERCEPTION_SENSOR_MODELS_HPP_
#define MASS_PERCEPTION_SENSOR_MODELS_HPP_

#include <cmath>
#include <algorithm>
#include "mass_perception/evidence_theory.hpp"

namespace mass_perception {

/**
 * @brief 天气条件
 */
enum class WeatherCondition {
    CLEAR,      // 晴朗
    LIGHT_FOG,  // 轻雾
    DENSE_FOG,  // 浓雾
    RAIN,       // 雨
    HEAVY_RAIN, // 大雨
    SNOW        // 雪
};

/**
 * @brief 海况等级 (Douglas Sea Scale)
 */
enum class SeaState {
    CALM = 0,        // 0级 - 平静
    SMOOTH = 1,      // 1级 - 微浪
    SLIGHT = 2,      // 2级 - 轻浪
    MODERATE = 3,    // 3级 - 中浪
    ROUGH = 4,       // 4级 - 大浪
    VERY_ROUGH = 5,  // 5级 - 巨浪
    HIGH = 6         // 6级+ - 狂浪
};

/**
 * @brief 传感器观测数据
 */
struct SensorObservation {
    double x, y, z;           // 目标位置
    double distance;          // 距离
    double intensity;         // 强度/回波强度
    double confidence;        // 原始置信度
    bool is_detection;        // 是否检测到目标
};

/**
 * @brief LiDAR传感器模型
 */
class LiDARModel {
public:
    static constexpr double MAX_RANGE = 120.0;          // 最大探测距离(m)
    static constexpr double MIN_RANGE = 0.5;            // 最小探测距离(m)
    static constexpr double ANGULAR_RESOLUTION = 0.2;   // 角分辨率(度)
    
    /**
     * @brief 计算LiDAR在当前条件下的可信度
     */
    static SensorReliability computeReliability(
        double distance, 
        WeatherCondition weather,
        SeaState sea_state) {
        
        SensorReliability rel;
        
        // 1. 距离可信度 - 远距离检测能力下降
        if (distance < MIN_RANGE || distance > MAX_RANGE) {
            rel.range_reliability = 0.0;
        } else {
            rel.range_reliability = 1.0 - std::pow(distance / MAX_RANGE, 2) * 0.3;
        }
        
        // 2. 天气影响因子 - LiDAR受雾霾影响大
        switch (weather) {
            case WeatherCondition::CLEAR:
                rel.weather_factor = 1.0;
                break;
            case WeatherCondition::LIGHT_FOG:
                rel.weather_factor = 0.7;  // 轻雾明显降低
                break;
            case WeatherCondition::DENSE_FOG:
                rel.weather_factor = 0.2;  // 浓雾严重影响
                break;
            case WeatherCondition::RAIN:
                rel.weather_factor = 0.6;
                break;
            case WeatherCondition::HEAVY_RAIN:
                rel.weather_factor = 0.3;
                break;
            case WeatherCondition::SNOW:
                rel.weather_factor = 0.4;
                break;
        }
        
        // 3. 海况影响 - 大浪会产生大量虚假检测
        double sea_factor = 1.0 - static_cast<int>(sea_state) * 0.1;
        rel.detection_reliability = std::max(0.3, sea_factor * 0.95);
        
        return rel;
    }
    
    /**
     * @brief 将LiDAR检测转换为BPA
     */
    static BPA observationToBPA(const SensorObservation& obs,
                                 WeatherCondition weather,
                                 SeaState sea_state) {
        SensorReliability rel = computeReliability(obs.distance, weather, sea_state);
        double overall_rel = rel.overallReliability();
        
        BPA bpa;
        if (obs.is_detection) {
            // 检测到目标
            bpa.occupied = overall_rel * obs.confidence;
            bpa.free = 0.0;
            bpa.unknown = 1.0 - bpa.occupied;
        } else {
            // 未检测到目标
            bpa.occupied = 0.0;
            bpa.free = overall_rel * 0.9;  // 空旷区域可信度
            bpa.unknown = 1.0 - bpa.free;
        }
        
        bpa.normalize();
        return bpa;
    }
};

/**
 * @brief 毫米波雷达模型
 */
class RadarModel {
public:
    static constexpr double MAX_RANGE = 200.0;   // 最大探测距离(m)
    static constexpr double MIN_RANGE = 1.0;
    static constexpr double FOV = 120.0;         // 视场角(度)
    
    /**
     * @brief 计算雷达在当前条件下的可信度
     */
    static SensorReliability computeReliability(
        double distance, 
        WeatherCondition weather,
        SeaState sea_state) {
        
        SensorReliability rel;
        
        // 1. 距离可信度 - 雷达远距离性能好
        if (distance < MIN_RANGE || distance > MAX_RANGE) {
            rel.range_reliability = 0.0;
        } else {
            rel.range_reliability = 1.0 - std::pow(distance / MAX_RANGE, 3) * 0.2;
        }
        
        // 2. 天气影响因子 - 雷达对天气不敏感
        switch (weather) {
            case WeatherCondition::CLEAR:
                rel.weather_factor = 1.0;
                break;
            case WeatherCondition::LIGHT_FOG:
                rel.weather_factor = 0.98;  // 几乎不受影响
                break;
            case WeatherCondition::DENSE_FOG:
                rel.weather_factor = 0.95;
                break;
            case WeatherCondition::RAIN:
                rel.weather_factor = 0.90;
                break;
            case WeatherCondition::HEAVY_RAIN:
                rel.weather_factor = 0.80;  // 大雨有一定衰减
                break;
            case WeatherCondition::SNOW:
                rel.weather_factor = 0.85;
                break;
        }
        
        // 3. 海况影响 - 海杂波是雷达主要干扰源
        double sea_factor = 1.0 - static_cast<int>(sea_state) * 0.12;
        rel.detection_reliability = std::max(0.4, sea_factor * 0.92);
        
        return rel;
    }
    
    /**
     * @brief 将雷达检测转换为BPA
     */
    static BPA observationToBPA(const SensorObservation& obs,
                                 WeatherCondition weather,
                                 SeaState sea_state) {
        SensorReliability rel = computeReliability(obs.distance, weather, sea_state);
        double overall_rel = rel.overallReliability();
        
        BPA bpa;
        if (obs.is_detection) {
            // 检测到目标
            bpa.occupied = overall_rel * obs.confidence;
            bpa.free = 0.0;
            bpa.unknown = 1.0 - bpa.occupied;
        } else {
            bpa.occupied = 0.0;
            bpa.free = overall_rel * 0.85;
            bpa.unknown = 1.0 - bpa.free;
        }
        
        bpa.normalize();
        return bpa;
    }
};

/**
 * @brief 视觉相机模型
 */
class CameraModel {
public:
    static constexpr double MAX_RANGE = 300.0;   // 最大有效距离(m)
    static constexpr double MIN_RANGE = 2.0;
    static constexpr double FOV_H = 90.0;        // 水平视场角
    static constexpr double FOV_V = 60.0;        // 垂直视场角
    
    /**
     * @brief 计算相机在当前条件下的可信度
     */
    static SensorReliability computeReliability(
        double distance, 
        WeatherCondition weather,
        SeaState sea_state,
        double ambient_light = 1.0) {  // 环境光照 (0-1)
        
        SensorReliability rel;
        
        // 1. 距离可信度 - 远距离目标像素尺寸小
        if (distance < MIN_RANGE || distance > MAX_RANGE) {
            rel.range_reliability = 0.0;
        } else {
            rel.range_reliability = 1.0 - std::pow(distance / MAX_RANGE, 1.5) * 0.5;
        }
        
        // 2. 天气影响因子 - 相机对能见度敏感
        switch (weather) {
            case WeatherCondition::CLEAR:
                rel.weather_factor = 1.0;
                break;
            case WeatherCondition::LIGHT_FOG:
                rel.weather_factor = 0.5;  // 雾对视觉影响大
                break;
            case WeatherCondition::DENSE_FOG:
                rel.weather_factor = 0.1;  // 浓雾基本无法使用
                break;
            case WeatherCondition::RAIN:
                rel.weather_factor = 0.4;  // 雨滴遮挡镜头
                break;
            case WeatherCondition::HEAVY_RAIN:
                rel.weather_factor = 0.15;
                break;
            case WeatherCondition::SNOW:
                rel.weather_factor = 0.3;
                break;
        }
        
        // 3. 光照影响
        double light_factor = 0.3 + 0.7 * ambient_light;  // 低光照时性能下降
        rel.weather_factor *= light_factor;
        
        // 4. 海况影响 - 波浪会导致视觉混淆
        double sea_factor = 1.0 - static_cast<int>(sea_state) * 0.08;
        rel.detection_reliability = std::max(0.3, sea_factor * 0.90);
        
        return rel;
    }
    
    /**
     * @brief 将相机检测转换为BPA
     */
    static BPA observationToBPA(const SensorObservation& obs,
                                 WeatherCondition weather,
                                 SeaState sea_state,
                                 double ambient_light = 1.0) {
        SensorReliability rel = computeReliability(obs.distance, weather, sea_state, ambient_light);
        double overall_rel = rel.overallReliability();
        
        BPA bpa;
        if (obs.is_detection) {
            bpa.occupied = overall_rel * obs.confidence;
            bpa.free = 0.0;
            bpa.unknown = 1.0 - bpa.occupied;
        } else {
            bpa.occupied = 0.0;
            bpa.free = overall_rel * 0.8;
            bpa.unknown = 1.0 - bpa.free;
        }
        
        bpa.normalize();
        return bpa;
    }
};

/**
 * @brief 多传感器融合管理器
 */
class MultiSensorFusion {
public:
    /**
     * @brief 融合多个传感器的观测结果
     */
    static BPA fuseSensorObservations(
        const std::vector<BPA>& lidar_bpas,
        const std::vector<BPA>& radar_bpas,
        const std::vector<BPA>& camera_bpas,
        const std::vector<SensorReliability>& lidar_rels,
        const std::vector<SensorReliability>& radar_rels,
        const std::vector<SensorReliability>& camera_rels) {
        
        std::vector<BPA> all_bpas;
        std::vector<SensorReliability> all_rels;
        
        // 收集所有BPA和可信度
        for (size_t i = 0; i < lidar_bpas.size(); ++i) {
            all_bpas.push_back(lidar_bpas[i]);
            all_rels.push_back(i < lidar_rels.size() ? lidar_rels[i] : SensorReliability());
        }
        for (size_t i = 0; i < radar_bpas.size(); ++i) {
            all_bpas.push_back(radar_bpas[i]);
            all_rels.push_back(i < radar_rels.size() ? radar_rels[i] : SensorReliability());
        }
        for (size_t i = 0; i < camera_bpas.size(); ++i) {
            all_bpas.push_back(camera_bpas[i]);
            all_rels.push_back(i < camera_rels.size() ? camera_rels[i] : SensorReliability());
        }
        
        if (all_bpas.empty()) {
            return BPA();  // 无观测，返回完全不确定
        }
        
        // 使用自适应融合处理冲突
        return DempsterShafer::adaptiveFusion(all_bpas, all_rels);
    }
};

}  // namespace mass_perception

#endif  // MASS_PERCEPTION_SENSOR_MODELS_HPP_
