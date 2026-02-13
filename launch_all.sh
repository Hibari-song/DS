#!/bin/bash
# MASS 感知系统一键启动脚本
# 启动顺序: 1. VRX仿真 → 2. 等待话题就绪 → 3. 感知节点 → 4. RViz

set -e

# 环境设置
source /opt/ros/humble/setup.bash
source /home/zihao/vrx_ws/install/setup.bash

echo "============================================"
echo "  MASS 多源协同感知系统启动"
echo "============================================"

# 清理之前的进程
echo "[1/5] 清理残留进程..."
pkill -f "gz sim" 2>/dev/null || true
pkill -f "parameter_bridge" 2>/dev/null || true
pkill -f "sensor_fusion_node" 2>/dev/null || true
pkill -f "target_identification" 2>/dev/null || true
pkill -f "data_compression" 2>/dev/null || true
pkill -f "rviz2" 2>/dev/null || true
sleep 3

# 启动VRX仿真
echo "[2/5] 启动VRX Gazebo仿真 (sydney_regatta)..."
ros2 launch vrx_gz competition.launch.py world:=sydney_regatta &
VRX_PID=$!
echo "  VRX PID: $VRX_PID"

# 等待仿真就绪
echo "[3/5] 等待仿真传感器话题就绪..."
MAX_WAIT=60
WAITED=0
while [ $WAITED -lt $MAX_WAIT ]; do
    if ros2 topic list 2>/dev/null | grep -q "/wamv/sensors/lidars/lidar_wamv_sensor/scan"; then
        echo "  ✓ LiDAR话题就绪! (等待了${WAITED}秒)"
        break
    fi
    sleep 2
    WAITED=$((WAITED + 2))
    echo "  等待中... (${WAITED}s/${MAX_WAIT}s)"
done

if [ $WAITED -ge $MAX_WAIT ]; then
    echo "  ⚠ 超时，继续启动..."
fi

# 列出可用传感器话题
echo ""
echo "  可用传感器话题:"
ros2 topic list 2>/dev/null | grep -E "wamv|pose" || echo "  (暂无话题)"
echo ""

# 启动感知节点 (VRX默认无radar/camera detection，禁用)
echo "[4/5] 启动MASS感知节点..."
ros2 launch mass_perception mass_perception.launch.py \
    radar_enabled:=false \
    camera_enabled:=false \
    prefer_scan:=true \
    algorithm_level:=3 \
    grid_width:=4000.0 \
    grid_height:=4000.0 \
    grid_resolution:=5.0 \
    fusion_update_rate:=10.0 \
    local_map_enabled:=true \
    local_map_forward:=2000.0 \
    local_map_backward:=2000.0 \
    local_map_half_width:=2000.0 \
    local_map_resolution:=5.0 \
    use_temporal_stability:=true &
PERCEPTION_PID=$!
echo "  感知节点 PID: $PERCEPTION_PID"
sleep 3

# 启动RViz
echo "[5/6] 启动RViz2可视化..."
rviz2 -d /home/zihao/vrx_ws/mass_perception.rviz &
RVIZ_PID=$!
echo "  RViz PID: $RVIZ_PID"
sleep 2

# 启动中文可视化界面
echo "[6/6] 启动中文风险栅格可视化..."
python3 /home/zihao/vrx_ws/src/mass_perception/scripts/mass_viz_chinese.py &
VIZ_PID=$!
echo "  可视化界面 PID: $VIZ_PID"

echo ""
echo "============================================"
echo "  所有组件已启动!"
echo "  VRX仿真:       PID $VRX_PID"
echo "  感知节点:       PID $PERCEPTION_PID"
echo "  RViz可视化:     PID $RVIZ_PID"
echo "  中文可视化:     PID $VIZ_PID"
echo ""
echo "  按 Ctrl+C 停止所有进程"
echo "============================================"

# 等待中断信号
trap "echo '正在停止所有进程...'; kill $VIZ_PID $RVIZ_PID $PERCEPTION_PID $VRX_PID 2>/dev/null; wait; echo '已停止'" SIGINT SIGTERM

wait
