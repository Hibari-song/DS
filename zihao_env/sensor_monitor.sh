#!/bin/bash
# 传感器数据监控脚本
# 显示所有传感器的实时数据

source /opt/ros/humble/setup.bash
source ~/vrx_ws/install/setup.bash

echo "============================================"
echo "    VRX 多传感器数据监控"
echo "============================================"
echo ""
echo "可用传感器:"
echo "  - 4个相机 (front_left, front_right, side_left, side_right)"
echo "  - GPS 定位"
echo "  - IMU 惯性测量"
echo "  - 16线激光雷达"
echo ""

case "$1" in
    gps)
        echo "=== GPS 数据 (Ctrl+C 退出) ==="
        ros2 topic echo /wamv/sensors/gps/gps/fix
        ;;
    imu)
        echo "=== IMU 数据 (Ctrl+C 退出) ==="
        ros2 topic echo /wamv/sensors/imu/imu/data
        ;;
    lidar)
        echo "=== Lidar 扫描数据 (Ctrl+C 退出) ==="
        ros2 topic echo /wamv/sensors/lidars/lidar_wamv_sensor/scan
        ;;
    camera)
        echo "=== 相机信息 ==="
        ros2 topic info /wamv/sensors/cameras/front_left_camera_sensor/image_raw
        echo ""
        echo "查看相机图像请使用:"
        echo "  ros2 run rqt_image_view rqt_image_view"
        echo "或"
        echo "  rviz2"
        ;;
    list)
        echo "=== 所有传感器话题 ==="
        ros2 topic list | grep -E "camera|image|lidar|imu|gps|navsat"
        ;;
    hz)
        echo "=== 传感器频率测试 ==="
        echo "GPS 频率:"
        timeout 5 ros2 topic hz /wamv/sensors/gps/gps/fix 2>/dev/null | tail -3
        echo ""
        echo "IMU 频率:"
        timeout 5 ros2 topic hz /wamv/sensors/imu/imu/data 2>/dev/null | tail -3
        echo ""
        echo "Lidar 频率:"
        timeout 5 ros2 topic hz /wamv/sensors/lidars/lidar_wamv_sensor/scan 2>/dev/null | tail -3
        echo ""
        echo "前左相机频率:"
        timeout 5 ros2 topic hz /wamv/sensors/cameras/front_left_camera_sensor/image_raw 2>/dev/null | tail -3
        ;;
    sample)
        echo "=== 传感器数据样本 ==="
        echo ""
        echo "--- GPS 位置 ---"
        ros2 topic echo /wamv/sensors/gps/gps/fix --once 2>/dev/null | head -10
        echo ""
        echo "--- IMU 数据 ---"
        ros2 topic echo /wamv/sensors/imu/imu/data --once 2>/dev/null | head -15
        echo ""
        echo "--- Lidar 扫描信息 ---"
        ros2 topic echo /wamv/sensors/lidars/lidar_wamv_sensor/scan --once 2>/dev/null | head -10
        ;;
    *)
        echo "用法: $0 {gps|imu|lidar|camera|list|hz|sample}"
        echo ""
        echo "  gps     - 实时显示 GPS 数据"
        echo "  imu     - 实时显示 IMU 数据"
        echo "  lidar   - 实时显示 Lidar 数据"
        echo "  camera  - 显示相机信息和查看方法"
        echo "  list    - 列出所有传感器话题"
        echo "  hz      - 测试传感器频率"
        echo "  sample  - 获取各传感器数据样本"
        ;;
esac
