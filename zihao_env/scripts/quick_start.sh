#!/bin/bash
# =============================================================================
# VRX 快速入门脚本
# =============================================================================
# 用法: ./quick_start.sh [模式]
#
# 模式:
#   demo     - 快速演示 (30秒, 3个目标)
#   test     - 标准测试 (60秒, 5个目标)
#   full     - 完整实验 (120秒, 10个目标)
#   manual   - 手动模式 (只启动仿真)
#
# 示例:
#   ./quick_start.sh demo      # 快速看效果
#   ./quick_start.sh manual    # 手动控制船
# =============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 颜色
GREEN='\033[0;32m'
CYAN='\033[0;36m'
YELLOW='\033[1;33m'
NC='\033[0m'

# 默认模式
MODE=${1:-"demo"}

echo -e "${CYAN}"
echo "╔═══════════════════════════════════════════════╗"
echo "║        🚢 VRX 感知规划验证环境                  ║"
echo "╠═══════════════════════════════════════════════╣"
echo -e "║  模式: ${YELLOW}$MODE${CYAN}                                  "
echo "╚═══════════════════════════════════════════════╝"
echo -e "${NC}"

case "$MODE" in
    demo)
        echo -e "${GREEN}🎯 演示模式: 快速体验${NC}"
        echo "   - 时长: 30秒"
        echo "   - 目标: 3个"
        echo "   - 场景: 大雾"
        echo ""
        "$SCRIPT_DIR/run_full_pipeline.sh" --duration 30 --num-targets 3 --preset foggy
        ;;
    test)
        echo -e "${GREEN}🧪 测试模式: 标准测试${NC}"
        echo "   - 时长: 60秒"
        echo "   - 目标: 5个"
        echo ""
        "$SCRIPT_DIR/run_full_pipeline.sh" --duration 60 --num-targets 5
        ;;
    full)
        echo -e "${GREEN}📊 完整模式: 数据收集${NC}"
        echo "   - 时长: 120秒"
        echo "   - 目标: 10个"
        echo ""
        "$SCRIPT_DIR/run_full_pipeline.sh" --duration 120 --num-targets 10 --seed 42
        ;;
    manual)
        echo -e "${GREEN}🎮 手动模式: 只启动仿真${NC}"
        echo ""
        echo "正在启动仿真..."
        pkill -f "gz sim" 2>/dev/null || true
        sleep 2
        
        source /opt/ros/humble/setup.bash
        source ~/vrx_ws/install/setup.bash
        
        gz sim -r "$SCRIPT_DIR/../configs/perception_planning_scenario.sdf" &
        
        sleep 8
        echo ""
        echo -e "${GREEN}✅ 仿真已启动！${NC}"
        echo ""
        echo "📌 你可以:"
        echo "   1. 在 Gazebo 窗口中查看场景"
        echo "   2. 运行控制面板:"
        echo "      python3 $SCRIPT_DIR/../vrx_control_panel.py"
        echo ""
        echo "   3. 查看传感器数据:"
        echo "      ros2 topic list"
        echo "      ros2 topic echo /wamv/sensors/cameras/front_left_camera_sensor/image_raw"
        echo ""
        echo "   4. 手动生成目标:"
        echo "      python3 $SCRIPT_DIR/spawn_targets.py --num 5"
        echo ""
        echo "按 Ctrl+C 停止仿真"
        wait
        ;;
    help|--help|-h)
        head -20 "$0"
        exit 0
        ;;
    *)
        echo "未知模式: $MODE"
        echo "可用模式: demo, test, full, manual"
        exit 1
        ;;
esac
