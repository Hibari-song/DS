#!/bin/bash
# ==============================================================================
# VRX Episode Runner Script
# 运行完整的仿真 Episode，包含目标生成、数据记录、导出
#
# Usage:
#   ./scripts/run_episode.sh --scenario harbor --seed 42 --duration 60
#
# Smoke Test (< 5 min):
#   cd ~/vrx_ws/zihao_env
#   ./scripts/run_episode.sh --scenario harbor --seed 1 --duration 30 --dry-run
# ==============================================================================

set -e

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

# 默认参数
SCENARIO="harbor"
SEED=42
DURATION=60
NUM_TARGETS=8
DRY_RUN=false
HEADLESS=false
SKIP_SIM=false

# 路径
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE_DIR="$(dirname "$SCRIPT_DIR")"
VRX_WS="$(dirname "$BASE_DIR")"

# 解析参数
while [[ $# -gt 0 ]]; do
    case $1 in
        --scenario)
            SCENARIO="$2"
            shift 2
            ;;
        --seed)
            SEED="$2"
            shift 2
            ;;
        --duration)
            DURATION="$2"
            shift 2
            ;;
        --num-targets)
            NUM_TARGETS="$2"
            shift 2
            ;;
        --dry-run)
            DRY_RUN=true
            shift
            ;;
        --headless)
            HEADLESS=true
            shift
            ;;
        --skip-sim)
            SKIP_SIM=true
            shift
            ;;
        -h|--help)
            echo "Usage: $0 [OPTIONS]"
            echo ""
            echo "Options:"
            echo "  --scenario NAME    Scenario name (default: harbor)"
            echo "  --seed N           Random seed (default: 42)"
            echo "  --duration SEC     Episode duration in seconds (default: 60)"
            echo "  --num-targets N    Number of targets (default: 8)"
            echo "  --dry-run          Print commands without executing"
            echo "  --headless         Run Gazebo without GUI"
            echo "  --skip-sim         Skip starting simulation (assume already running)"
            echo "  -h, --help         Show this help"
            exit 0
            ;;
        *)
            echo "Unknown option: $1"
            exit 1
            ;;
    esac
done

# 生成 Run ID
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
RUN_ID="${SCENARIO}_seed${SEED}_${TIMESTAMP}"
OUTPUT_DIR="${BASE_DIR}/outputs/${RUN_ID}"

echo -e "${CYAN}"
echo "╔═══════════════════════════════════════════════════════════════╗"
echo "║                  VRX Episode Runner                           ║"
echo "╠═══════════════════════════════════════════════════════════════╣"
echo "║  Scenario:    ${SCENARIO}"
echo "║  Seed:        ${SEED}"
echo "║  Duration:    ${DURATION}s"
echo "║  Targets:     ${NUM_TARGETS}"
echo "║  Run ID:      ${RUN_ID}"
echo "║  Output:      ${OUTPUT_DIR}"
echo "╚═══════════════════════════════════════════════════════════════╝"
echo -e "${NC}"

# Source ROS2
source /opt/ros/humble/setup.bash
source "${VRX_WS}/install/setup.bash" 2>/dev/null || true

# 创建输出目录
mkdir -p "${OUTPUT_DIR}"
mkdir -p "${OUTPUT_DIR}/rosbag"
mkdir -p "${OUTPUT_DIR}/dataset"

# 保存运行参数
cat > "${OUTPUT_DIR}/params.json" << EOF
{
    "scenario": "${SCENARIO}",
    "seed": ${SEED},
    "duration": ${DURATION},
    "num_targets": ${NUM_TARGETS},
    "run_id": "${RUN_ID}",
    "timestamp": "${TIMESTAMP}"
}
EOF

echo -e "${GREEN}[1/5] Run parameters saved${NC}"

# ============================================
# Step 1: 启动仿真 (如果没有跳过)
# ============================================
if [ "$SKIP_SIM" = false ]; then
    echo -e "${YELLOW}[2/5] Starting Gazebo simulation...${NC}"
    
    # 读取场景配置获取世界文件
    SCENARIO_CONFIG="${BASE_DIR}/configs/scenarios/${SCENARIO}.yaml"
    if [ -f "$SCENARIO_CONFIG" ]; then
        WORLD_FILE=$(grep "world_file:" "$SCENARIO_CONFIG" | awk '{print $2}' | tr -d '"')
        WORLD_PATH="${BASE_DIR}/configs/${WORLD_FILE}"
    else
        WORLD_PATH="${BASE_DIR}/configs/perception_planning_scenario.sdf"
    fi
    
    if [ "$DRY_RUN" = true ]; then
        echo "[DRY RUN] Would start: gz sim -r ${WORLD_PATH}"
    else
        # 先关闭可能存在的仿真
        pkill -f "gz sim" 2>/dev/null || true
        sleep 2
        
        # 启动 Gazebo
        if [ "$HEADLESS" = true ]; then
            gz sim -r -s "${WORLD_PATH}" &
        else
            gz sim -r "${WORLD_PATH}" &
        fi
        GZ_PID=$!
        
        echo "Gazebo PID: $GZ_PID"
        echo "Waiting for simulation to initialize..."
        sleep 8
        
        # 验证仿真启动
        if ! pgrep -f "gz sim" > /dev/null; then
            echo -e "${RED}ERROR: Gazebo failed to start${NC}"
            exit 1
        fi
    fi
else
    echo -e "${YELLOW}[2/5] Skipping simulation start (--skip-sim)${NC}"
fi

echo -e "${GREEN}[2/5] Simulation ready${NC}"

# ============================================
# Step 2: 生成目标
# ============================================
echo -e "${YELLOW}[3/5] Spawning targets...${NC}"

SPAWN_CMD="python3 ${SCRIPT_DIR}/spawn_targets.py --scenario ${SCENARIO} --seed ${SEED} --num ${NUM_TARGETS} --output-dir ${OUTPUT_DIR}"

if [ "$DRY_RUN" = true ]; then
    echo "[DRY RUN] Would run: ${SPAWN_CMD}"
else
    # 在后台运行 spawner (会持续发布 /scenario/targets)
    ${SPAWN_CMD} &
    SPAWNER_PID=$!
    
    echo "Spawner PID: $SPAWNER_PID"
    sleep 5
    
    # 验证目标话题
    echo "Verifying /scenario/targets topic..."
    timeout 5 ros2 topic echo /scenario/targets --once 2>/dev/null && echo "✓ Topic verified" || echo "⚠ Topic not available yet"
fi

echo -e "${GREEN}[3/6] Targets spawned${NC}"

# ============================================
# Step 3.5: 启动 Ground Truth 发布器
# ============================================
echo -e "${YELLOW}[4/6] Starting Ground Truth publisher...${NC}"

GT_CMD="python3 ${SCRIPT_DIR}/gt_publisher.py --output-dir ${OUTPUT_DIR} --duration ${DURATION}"

if [ "$DRY_RUN" = true ]; then
    echo "[DRY RUN] Would run: ${GT_CMD}"
else
    ${GT_CMD} &
    GT_PID=$!
    echo "GT Publisher PID: $GT_PID"
    sleep 2
    
    # 验证 GT 话题
    echo "Verifying /gt/targets topic..."
    timeout 5 ros2 topic echo /gt/targets --once 2>/dev/null && echo "✓ GT Topic verified" || echo "⚠ GT Topic not available yet"
fi

echo -e "${GREEN}[4/6] GT Publisher running${NC}"

# ============================================
# Step 4: 录制数据 (如果不是 dry-run)
# ============================================
echo -e "${YELLOW}[5/6] Recording data for ${DURATION}s...${NC}"

ROSBAG_DIR="${OUTPUT_DIR}/rosbag"

# 要录制的话题
TOPICS=(
    "/scenario/targets"
    "/gt/targets"
    "/wamv/sensors/cameras/front_left_camera/image"
    "/wamv/sensors/cameras/front_right_camera/image"
    "/wamv/sensors/lidars/lidar_wamv/scan/points"
    "/wamv/sensors/gps/gps/fix"
    "/wamv/sensors/imu/imu/imu"
    "/clock"
)

if [ "$DRY_RUN" = true ]; then
    echo "[DRY RUN] Would record topics: ${TOPICS[*]}"
    echo "[DRY RUN] Duration: ${DURATION}s"
else
    # 使用 ros2 bag record
    TOPIC_ARGS=""
    for topic in "${TOPICS[@]}"; do
        TOPIC_ARGS="${TOPIC_ARGS} ${topic}"
    done
    
    echo "Recording to: ${ROSBAG_DIR}"
    timeout ${DURATION} ros2 bag record -o "${ROSBAG_DIR}" ${TOPIC_ARGS} 2>/dev/null &
    ROSBAG_PID=$!
    
    echo "Rosbag PID: $ROSBAG_PID"
    echo "Recording for ${DURATION} seconds..."
    
    # 等待录制完成
    sleep ${DURATION}
    
    # 停止录制
    kill $ROSBAG_PID 2>/dev/null || true
fi

echo -e "${GREEN}[5/6] Recording complete${NC}"

# ============================================
# Step 5: 清理并保存结果
# ============================================
echo -e "${YELLOW}[6/6] Cleaning up and saving results...${NC}"

if [ "$DRY_RUN" = false ]; then
    # 停止 spawner 和 GT publisher
    kill $SPAWNER_PID 2>/dev/null || true
    kill $GT_PID 2>/dev/null || true
    
    # 等待 GT CSV 导出
    sleep 2
    
    # 生成摘要
    cat > "${OUTPUT_DIR}/summary.txt" << EOF
VRX Episode Summary
==================
Run ID:       ${RUN_ID}
Scenario:     ${SCENARIO}
Seed:         ${SEED}
Duration:     ${DURATION}s
Num Targets:  ${NUM_TARGETS}
Timestamp:    ${TIMESTAMP}

Output Files:
- params.json       - Run parameters
- targets.json      - Generated targets
- gt.csv            - Ground truth data (10Hz)
- rosbag/           - ROS2 bag recording
- dataset/          - Exported dataset (to be generated)
EOF
    
    echo ""
    echo -e "${GREEN}═══════════════════════════════════════════════════════════════${NC}"
    echo -e "${GREEN}  Episode Complete!${NC}"
    echo -e "${GREEN}═══════════════════════════════════════════════════════════════${NC}"
    echo ""
    echo "Output directory: ${OUTPUT_DIR}"
    echo ""
    echo "Files created:"
    ls -la "${OUTPUT_DIR}"
    echo ""
    echo "Next steps:"
    echo "  1. Export dataset:  python3 scripts/export_dataset.py --input ${OUTPUT_DIR}"
    echo "  2. Run evaluation:  python3 scripts/evaluate.py --input ${OUTPUT_DIR}"
fi

echo -e "${GREEN}[6/6] Done!${NC}"
