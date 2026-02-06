#!/bin/bash
# =============================================================================
# VRX Full Pipeline Runner - Iteration G
# =============================================================================
# 一键运行完整的感知规划验证管线
#
# 功能:
#   1. 启动仿真环境
#   2. 生成目标
#   3. 启动GT发布器
#   4. 启动传感器降级
#   5. 数据记录
#   6. 风险网格
#   7. 离线分析
#
# 用法:
#   ./run_full_pipeline.sh [选项]
#
# 选项:
#   --scenario <name>   场景名称 (default: harbor)
#   --seed <number>     随机种子 (default: random)
#   --duration <sec>    运行时长 (default: 60)
#   --num-targets <n>   目标数量 (default: 5)
#   --preset <name>     传感器预设 (clear/foggy/rough_sea/night)
#   --output-dir <path> 输出目录 (default: outputs/run_<timestamp>)
#   --skip-sim          跳过仿真启动 (使用已运行的仿真)
#   --dry-run           仅显示计划，不执行
#   -h, --help          显示帮助
#
# 示例:
#   ./run_full_pipeline.sh --duration 30 --preset foggy
#   ./run_full_pipeline.sh --seed 42 --num-targets 10 --duration 120
#
# =============================================================================

set -e  # 遇到错误立即退出

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
NC='\033[0m' # No Color

# 默认参数
SCENARIO="harbor"
SEED=""
DURATION=60
NUM_TARGETS=5
PRESET=""
OUTPUT_DIR=""
SKIP_SIM=false
DRY_RUN=false

# 脚本目录
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")"
VRX_WS="$(dirname "$WS_DIR")"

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
        --preset)
            PRESET="$2"
            shift 2
            ;;
        --output-dir)
            OUTPUT_DIR="$2"
            shift 2
            ;;
        --skip-sim)
            SKIP_SIM=true
            shift
            ;;
        --dry-run)
            DRY_RUN=true
            shift
            ;;
        -h|--help)
            head -50 "$0" | tail -45
            exit 0
            ;;
        *)
            echo -e "${RED}Unknown option: $1${NC}"
            exit 1
            ;;
    esac
done

# 生成随机种子
if [ -z "$SEED" ]; then
    SEED=$RANDOM
fi

# 生成运行ID和输出目录
RUN_ID="${SCENARIO}_seed${SEED}_$(date +%Y%m%d_%H%M%S)"
if [ -z "$OUTPUT_DIR" ]; then
    OUTPUT_DIR="$SCRIPT_DIR/../outputs/$RUN_ID"
fi

# 打印配置
echo -e "${CYAN}"
echo "╔════════════════════════════════════════════════════════════╗"
echo "║           VRX Full Pipeline Runner                         ║"
echo "╠════════════════════════════════════════════════════════════╣"
echo -e "║  Scenario:    ${YELLOW}$SCENARIO${CYAN}                                      "
echo -e "║  Seed:        ${YELLOW}$SEED${CYAN}                                          "
echo -e "║  Duration:    ${YELLOW}${DURATION}s${CYAN}                                        "
echo -e "║  Targets:     ${YELLOW}$NUM_TARGETS${CYAN}                                         "
echo -e "║  Preset:      ${YELLOW}${PRESET:-default}${CYAN}                                     "
echo -e "║  Output:      ${YELLOW}$OUTPUT_DIR${CYAN}  "
echo "╚════════════════════════════════════════════════════════════╝"
echo -e "${NC}"

if [ "$DRY_RUN" = true ]; then
    echo -e "${YELLOW}[DRY-RUN] Would execute the following steps:${NC}"
    echo "  1. Create output directory: $OUTPUT_DIR"
    echo "  2. Start/check simulation"
    echo "  3. Spawn $NUM_TARGETS targets with seed $SEED"
    echo "  4. Start GT publisher"
    echo "  5. Start sensor degradation (preset: ${PRESET:-default})"
    echo "  6. Start data logger for ${DURATION}s"
    echo "  7. Start risk grid publisher"
    echo "  8. Wait for recording to complete"
    echo "  9. Run offline analysis"
    echo ""
    echo -e "${GREEN}[DRY-RUN] Complete. No changes made.${NC}"
    exit 0
fi

# 创建输出目录
mkdir -p "$OUTPUT_DIR"
echo -e "${GREEN}✓ Created output directory${NC}"

# 保存配置
cat > "$OUTPUT_DIR/config.json" << EOF
{
    "scenario": "$SCENARIO",
    "seed": $SEED,
    "duration": $DURATION,
    "num_targets": $NUM_TARGETS,
    "preset": "${PRESET:-default}",
    "run_id": "$RUN_ID",
    "timestamp": "$(date -Iseconds)"
}
EOF

# 设置环境
source /opt/ros/humble/setup.bash
source "$VRX_WS/install/setup.bash"

# PID数组用于清理
PIDS=()

# 清理函数
cleanup() {
    echo -e "\n${YELLOW}Cleaning up...${NC}"
    for pid in "${PIDS[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            kill "$pid" 2>/dev/null || true
        fi
    done
    sleep 2
    echo -e "${GREEN}Cleanup complete${NC}"
}
trap cleanup EXIT

# ============================================================================
# Step 1: 启动仿真
# ============================================================================
echo -e "\n${BLUE}[Step 1/7] Starting simulation...${NC}"

if [ "$SKIP_SIM" = true ]; then
    echo -e "${YELLOW}  Skipping simulation (--skip-sim)${NC}"
    # 验证仿真是否运行
    if ! pgrep -f "gz sim" > /dev/null; then
        echo -e "${RED}  ERROR: Simulation not running!${NC}"
        exit 1
    fi
    echo -e "${GREEN}  ✓ Simulation already running${NC}"
else
    # 停止旧仿真
    pkill -f "gz sim" 2>/dev/null || true
    sleep 2
    
    # 启动仿真
    SDF_FILE="$SCRIPT_DIR/../configs/perception_planning_scenario.sdf"
    if [ ! -f "$SDF_FILE" ]; then
        echo -e "${RED}  ERROR: SDF file not found: $SDF_FILE${NC}"
        exit 1
    fi
    
    gz sim -r "$SDF_FILE" &
    PIDS+=($!)
    
    # 等待仿真启动
    echo -e "  Waiting for simulation to start..."
    sleep 10
    
    if pgrep -f "gz sim" > /dev/null; then
        echo -e "${GREEN}  ✓ Simulation started${NC}"
    else
        echo -e "${RED}  ERROR: Simulation failed to start${NC}"
        exit 1
    fi
fi

# ============================================================================
# Step 2: 生成目标
# ============================================================================
echo -e "\n${BLUE}[Step 2/7] Spawning targets...${NC}"

python3 "$SCRIPT_DIR/spawn_targets.py" \
    --scenario "$SCENARIO" \
    --seed "$SEED" \
    --num "$NUM_TARGETS" \
    --output-dir "$OUTPUT_DIR" &
SPAWN_PID=$!
PIDS+=($SPAWN_PID)

sleep 5
echo -e "${GREEN}  ✓ Target spawner started${NC}"

# ============================================================================
# Step 3: 启动GT发布器
# ============================================================================
echo -e "\n${BLUE}[Step 3/7] Starting GT publisher...${NC}"

python3 "$SCRIPT_DIR/gt_publisher.py" \
    --output-dir "$OUTPUT_DIR" &
GT_PID=$!
PIDS+=($GT_PID)

sleep 2
echo -e "${GREEN}  ✓ GT publisher started${NC}"

# ============================================================================
# Step 4: 启动传感器降级
# ============================================================================
echo -e "\n${BLUE}[Step 4/7] Starting sensor degradation...${NC}"

DEGRADE_ARGS=""
if [ -n "$PRESET" ]; then
    DEGRADE_ARGS="--preset $PRESET"
fi

python3 "$SCRIPT_DIR/sensor_degradation.py" $DEGRADE_ARGS &
DEGRADE_PID=$!
PIDS+=($DEGRADE_PID)

sleep 2
echo -e "${GREEN}  ✓ Sensor degradation started (${PRESET:-default})${NC}"

# ============================================================================
# Step 5: 启动风险网格
# ============================================================================
echo -e "\n${BLUE}[Step 5/7] Starting risk grid publisher...${NC}"

python3 "$SCRIPT_DIR/risk_grid.py" \
    --output-dir "$OUTPUT_DIR" &
RISK_PID=$!
PIDS+=($RISK_PID)

sleep 2
echo -e "${GREEN}  ✓ Risk grid publisher started${NC}"

# ============================================================================
# Step 6: 数据记录
# ============================================================================
echo -e "\n${BLUE}[Step 6/7] Starting data recording (${DURATION}s)...${NC}"

python3 "$SCRIPT_DIR/data_logger.py" \
    --output-dir "$OUTPUT_DIR" \
    --duration "$DURATION" &
LOGGER_PID=$!
PIDS+=($LOGGER_PID)

# 显示进度
echo -e "  Recording in progress..."
for ((i=0; i<$DURATION; i+=10)); do
    sleep 10
    remaining=$((DURATION - i - 10))
    if [ $remaining -gt 0 ]; then
        echo -e "  ${CYAN}... ${remaining}s remaining${NC}"
    fi
done

# 等待logger完成
wait $LOGGER_PID 2>/dev/null || true
echo -e "${GREEN}  ✓ Recording complete${NC}"

# ============================================================================
# Step 7: 停止并分析
# ============================================================================
echo -e "\n${BLUE}[Step 7/7] Running offline analysis...${NC}"

# 停止所有节点 (让它们导出数据)
for pid in $GT_PID $RISK_PID $DEGRADE_PID $SPAWN_PID; do
    if kill -0 "$pid" 2>/dev/null; then
        kill -SIGTERM "$pid" 2>/dev/null || true
    fi
done
sleep 3

# 运行分析
python3 "$SCRIPT_DIR/analyze_episode.py" \
    --input-dir "$OUTPUT_DIR" || true

echo -e "${GREEN}  ✓ Analysis complete${NC}"

# ============================================================================
# 完成
# ============================================================================
echo -e "\n${GREEN}"
echo "╔════════════════════════════════════════════════════════════╗"
echo "║                    Pipeline Complete!                      ║"
echo "╠════════════════════════════════════════════════════════════╣"
echo -e "║  Output Directory: ${NC}$OUTPUT_DIR${GREEN}"
echo "║                                                            ║"
echo "║  Generated Files:                                          ║"
echo "║    - config.json         (run configuration)               ║"
echo "║    - targets.json        (spawned targets)                 ║"
echo "║    - gt.csv              (ground truth)                    ║"
echo "║    - risk.csv            (risk data)                       ║"
echo "║    - sensors.csv         (sensor statistics)               ║"
echo "║    - recording_summary.json                                ║"
echo "║    - analysis_report.txt                                   ║"
echo "║    - metrics.json                                          ║"
echo "║    - *.png               (plots, if matplotlib available)  ║"
echo "╚════════════════════════════════════════════════════════════╝"
echo -e "${NC}"

# 列出输出文件
echo -e "Output files:"
ls -la "$OUTPUT_DIR"
