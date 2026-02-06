#!/bin/bash
# VRX C++ 跟踪系统快速启动脚本

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$HOME/vrx_ws"

# 颜色
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

echo -e "${BLUE}╔══════════════════════════════════════════╗${NC}"
echo -e "${BLUE}║     VRX C++ 跟踪系统启动器 v2.0         ║${NC}"
echo -e "${BLUE}╚══════════════════════════════════════════╝${NC}"

# 默认参数
NUM_TARGETS=${1:-5}
SEED=${2:-$RANDOM}

# 检查编译
if [ ! -f "$WS_DIR/install/vrx_tracker/lib/vrx_tracker/target_tracker_node" ]; then
    echo -e "${YELLOW}⚠ 未找到编译产物，正在编译...${NC}"
    cd "$WS_DIR"
    colcon build --packages-select vrx_tracker --cmake-args -DCMAKE_BUILD_TYPE=Release
fi

# Source环境
source "$WS_DIR/install/setup.bash"

echo -e "${GREEN}✓ 环境已加载${NC}"
echo -e "${BLUE}  目标数量: $NUM_TARGETS${NC}"
echo -e "${BLUE}  随机种子: $SEED${NC}"

# 清理旧进程
echo -e "${YELLOW}清理旧进程...${NC}"
pkill -f "target_tracker_node|gt_publisher_node|target_spawner_node|sensor_monitor_node" 2>/dev/null || true
sleep 1

# 启动系统
echo -e "${GREEN}启动跟踪系统...${NC}"

ros2 launch vrx_tracker tracking_system.launch.py \
    num_targets:=$NUM_TARGETS \
    seed:=$SEED \
    world_name:=sydney_regatta &

LAUNCH_PID=$!

# 等待启动
sleep 5

# 验证
echo -e "${BLUE}验证话题...${NC}"
ros2 topic list | grep -E "tracker|gt|scenario|sensor" || true

echo ""
echo -e "${GREEN}╔══════════════════════════════════════════╗${NC}"
echo -e "${GREEN}║        ✓ 系统启动完成                   ║${NC}"
echo -e "${GREEN}╠══════════════════════════════════════════╣${NC}"
echo -e "${GREEN}║  话题:                                   ║${NC}"
echo -e "${GREEN}║    /scenario/targets  - 目标列表        ║${NC}"
echo -e "${GREEN}║    /gt/targets        - 真值位置        ║${NC}"
echo -e "${GREEN}║    /tracker/targets   - 跟踪结果        ║${NC}"
echo -e "${GREEN}║    /sensor/status     - 传感器状态      ║${NC}"
echo -e "${GREEN}╠══════════════════════════════════════════╣${NC}"
echo -e "${GREEN}║  验证命令:                               ║${NC}"
echo -e "${GREEN}║    ros2 topic echo /tracker/targets     ║${NC}"
echo -e "${GREEN}╚══════════════════════════════════════════╝${NC}"

# 保持运行
wait $LAUNCH_PID
