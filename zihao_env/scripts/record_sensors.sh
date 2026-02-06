#!/bin/bash
# ============================================
# VRX 传感器数据录制脚本
# 用于录制多传感器数据供算法离线测试
# ============================================

set -e

# 配置
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RECORD_DIR="${SCRIPT_DIR}/../recordings"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
BAG_NAME="vrx_sensors_${TIMESTAMP}"

# 颜色
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m'

log_info() { echo -e "${GREEN}[INFO]${NC} $1"; }
log_warn() { echo -e "${YELLOW}[WARN]${NC} $1"; }
log_error() { echo -e "${RED}[ERROR]${NC} $1"; }

# 帮助信息
show_help() {
    echo "VRX 传感器数据录制脚本"
    echo ""
    echo "用法: $0 [选项]"
    echo ""
    echo "选项:"
    echo "  -a, --all        录制所有传感器数据 (默认)"
    echo "  -c, --camera     只录制相机数据"
    echo "  -l, --lidar      只录制激光雷达数据"
    echo "  -n, --nav        只录制导航数据 (GPS+IMU)"
    echo "  -m, --minimal    最小数据集 (GPS+IMU+前相机)"
    echo "  -d, --duration   录制时长 (秒), 0表示手动停止"
    echo "  -o, --output     输出目录"
    echo "  -h, --help       显示帮助"
    echo ""
    echo "示例:"
    echo "  $0 -a              # 录制所有传感器"
    echo "  $0 -m -d 60        # 最小数据集录制60秒"
    echo "  $0 -n              # 只录制导航数据"
}

# 解析参数
MODE="all"
DURATION=0
OUTPUT_DIR="$RECORD_DIR"

while [[ $# -gt 0 ]]; do
    case $1 in
        -a|--all) MODE="all"; shift ;;
        -c|--camera) MODE="camera"; shift ;;
        -l|--lidar) MODE="lidar"; shift ;;
        -n|--nav) MODE="nav"; shift ;;
        -m|--minimal) MODE="minimal"; shift ;;
        -d|--duration) DURATION="$2"; shift 2 ;;
        -o|--output) OUTPUT_DIR="$2"; shift 2 ;;
        -h|--help) show_help; exit 0 ;;
        *) log_error "未知参数: $1"; show_help; exit 1 ;;
    esac
done

# 创建输出目录
mkdir -p "$OUTPUT_DIR"

# 定义话题
TOPICS_ALL=(
    # 相机
    "/wamv/sensors/cameras/front_left_camera_sensor/image_raw"
    "/wamv/sensors/cameras/front_left_camera_sensor/camera_info"
    "/wamv/sensors/cameras/front_right_camera_sensor/image_raw"
    "/wamv/sensors/cameras/front_right_camera_sensor/camera_info"
    "/wamv/sensors/cameras/side_left_camera_sensor/image_raw"
    "/wamv/sensors/cameras/side_right_camera_sensor/image_raw"
    # LiDAR
    "/wamv/sensors/lidars/lidar_wamv_sensor/scan"
    "/wamv/sensors/lidars/lidar_wamv_sensor/points"
    # 导航
    "/wamv/sensors/gps/gps/fix"
    "/wamv/sensors/imu/imu/data"
    # TF
    "/tf"
    "/tf_static"
)

TOPICS_CAMERA=(
    "/wamv/sensors/cameras/front_left_camera_sensor/image_raw"
    "/wamv/sensors/cameras/front_left_camera_sensor/camera_info"
    "/wamv/sensors/cameras/front_right_camera_sensor/image_raw"
    "/wamv/sensors/cameras/front_right_camera_sensor/camera_info"
    "/wamv/sensors/cameras/side_left_camera_sensor/image_raw"
    "/wamv/sensors/cameras/side_right_camera_sensor/image_raw"
)

TOPICS_LIDAR=(
    "/wamv/sensors/lidars/lidar_wamv_sensor/scan"
    "/wamv/sensors/lidars/lidar_wamv_sensor/points"
)

TOPICS_NAV=(
    "/wamv/sensors/gps/gps/fix"
    "/wamv/sensors/imu/imu/data"
    "/tf"
    "/tf_static"
)

TOPICS_MINIMAL=(
    "/wamv/sensors/cameras/front_left_camera_sensor/image_raw"
    "/wamv/sensors/cameras/front_left_camera_sensor/camera_info"
    "/wamv/sensors/gps/gps/fix"
    "/wamv/sensors/imu/imu/data"
    "/tf"
)

# 选择话题
case $MODE in
    all) TOPICS=("${TOPICS_ALL[@]}") ;;
    camera) TOPICS=("${TOPICS_CAMERA[@]}") ;;
    lidar) TOPICS=("${TOPICS_LIDAR[@]}") ;;
    nav) TOPICS=("${TOPICS_NAV[@]}") ;;
    minimal) TOPICS=("${TOPICS_MINIMAL[@]}") ;;
esac

# 检查 ROS2 环境
if [ -z "$ROS_DISTRO" ]; then
    source /opt/ros/humble/setup.bash
fi

source ~/vrx_ws/install/setup.bash 2>/dev/null || true

echo ""
echo "============================================"
echo "  VRX 传感器数据录制"
echo "============================================"
echo ""
log_info "录制模式: $MODE"
log_info "话题数量: ${#TOPICS[@]}"
log_info "输出目录: $OUTPUT_DIR"
log_info "录制时长: $([ $DURATION -eq 0 ] && echo '手动停止 (Ctrl+C)' || echo "${DURATION}秒")"
echo ""

# 显示话题列表
log_info "录制话题:"
for topic in "${TOPICS[@]}"; do
    echo "  - $topic"
done
echo ""

# 构建录制命令
CMD="ros2 bag record -o ${OUTPUT_DIR}/${BAG_NAME}"

for topic in "${TOPICS[@]}"; do
    CMD="$CMD $topic"
done

if [ $DURATION -gt 0 ]; then
    CMD="timeout ${DURATION}s $CMD"
fi

# 开始录制
log_info "开始录制... (按 Ctrl+C 停止)"
echo ""

eval $CMD

echo ""
log_info "录制完成!"
log_info "数据保存在: ${OUTPUT_DIR}/${BAG_NAME}"

# 显示文件信息
if [ -d "${OUTPUT_DIR}/${BAG_NAME}" ]; then
    echo ""
    log_info "数据包信息:"
    ros2 bag info "${OUTPUT_DIR}/${BAG_NAME}" 2>/dev/null || true
fi
