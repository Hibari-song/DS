#!/bin/bash
# ==============================================================================
# VRX 感知与规划验证环境 - 一键启动脚本
# ==============================================================================

set -e

BASE_DIR="$HOME/vrx_ws"
ENV_DIR="$BASE_DIR/zihao_env"
CONFIG_DIR="$ENV_DIR/configs"
SCRIPT_DIR="$ENV_DIR/scripts"

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
NC='\033[0m'

print_banner() {
    echo -e "${CYAN}"
    echo "╔══════════════════════════════════════════════════════════╗"
    echo "║       VRX 感知与规划验证环境 v2.0                         ║"
    echo "║       USV Perception & Planning Validation               ║"
    echo "╚══════════════════════════════════════════════════════════╝"
    echo -e "${NC}"
}

print_menu() {
    echo -e "${GREEN}请选择启动模式:${NC}"
    echo ""
    echo "  1) 完整环境启动 (仿真 + 控制面板)"
    echo "  2) 仅启动仿真环境"
    echo "  3) 仅启动控制面板"
    echo "  4) 启动航点任务测试"
    echo "  5) 启动传感器数据录制"
    echo "  6) 运行算法评估"
    echo "  7) 查看传感器状态"
    echo "  8) 查看可用话题列表"
    echo ""
    echo "  0) 退出"
    echo ""
}

# 检查依赖
check_dependencies() {
    echo -e "${YELLOW}检查依赖...${NC}"
    
    # ROS 2
    if [ -f /opt/ros/humble/setup.bash ]; then
        source /opt/ros/humble/setup.bash
        echo -e "  ${GREEN}✓${NC} ROS 2 Humble"
    else
        echo -e "  ${RED}✗${NC} ROS 2 Humble 未安装"
        exit 1
    fi
    
    # VRX
    if [ -f "$BASE_DIR/install/setup.bash" ]; then
        source "$BASE_DIR/install/setup.bash"
        echo -e "  ${GREEN}✓${NC} VRX 工作空间"
    else
        echo -e "  ${RED}✗${NC} VRX 未构建"
        exit 1
    fi
    
    # Gazebo
    if command -v gz &> /dev/null; then
        echo -e "  ${GREEN}✓${NC} Gazebo Sim"
    else
        echo -e "  ${RED}✗${NC} Gazebo 未安装"
        exit 1
    fi
    
    # Python 3
    if command -v python3 &> /dev/null; then
        echo -e "  ${GREEN}✓${NC} Python 3"
    else
        echo -e "  ${RED}✗${NC} Python 3 未安装"
        exit 1
    fi
    
    echo ""
}

# 启动仿真
start_simulation() {
    local world_file="$1"
    
    if [ -z "$world_file" ]; then
        echo -e "${YELLOW}选择场景:${NC}"
        echo "  1) 感知规划测试场景 (带障碍物)"
        echo "  2) 恶劣天气场景 (大雾大浪)"
        echo "  3) 默认场景"
        read -p "请选择 [1]: " scene_choice
        scene_choice=${scene_choice:-1}
        
        case $scene_choice in
            1) world_file="$CONFIG_DIR/perception_planning_scenario.sdf" ;;
            2) world_file="$CONFIG_DIR/sydney_regatta_wavy_foggy.sdf" ;;
            3) world_file="sydney_regatta.sdf" ;;
            *) world_file="$CONFIG_DIR/perception_planning_scenario.sdf" ;;
        esac
    fi
    
    echo -e "${GREEN}启动仿真环境...${NC}"
    echo -e "  场景: ${CYAN}$world_file${NC}"
    
    cd "$BASE_DIR"
    source install/setup.bash
    
    # 后台启动 Gazebo
    gz sim -r "$world_file" &
    GZ_PID=$!
    
    echo -e "${GREEN}✓ Gazebo 已启动 (PID: $GZ_PID)${NC}"
    
    # 等待 Gazebo 完全启动
    echo "等待 Gazebo 初始化..."
    sleep 5
    
    # 启动 ROS 桥接
    echo -e "${GREEN}启动 ROS 桥接...${NC}"
    ros2 launch vrx_gz competition.launch.py world:=sydney_regatta &
    
    echo -e "${GREEN}✓ 环境启动完成${NC}"
}

# 启动控制面板
start_control_panel() {
    echo -e "${GREEN}启动控制面板...${NC}"
    
    cd "$ENV_DIR"
    python3 vrx_perception_planning_panel.py &
    
    echo -e "${GREEN}✓ 控制面板已启动${NC}"
}

# 启动航点任务
start_waypoint_mission() {
    echo -e "${GREEN}启动航点任务...${NC}"
    
    cd "$BASE_DIR"
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    
    python3 "$SCRIPT_DIR/waypoint_manager.py"
}

# 启动数据录制
start_recording() {
    echo -e "${YELLOW}选择录制模式:${NC}"
    echo "  1) 全部传感器"
    echo "  2) 仅相机"
    echo "  3) 仅LiDAR"
    echo "  4) 仅导航数据"
    echo "  5) 精简模式"
    read -p "请选择 [1]: " mode_choice
    mode_choice=${mode_choice:-1}
    
    case $mode_choice in
        1) mode="all" ;;
        2) mode="camera" ;;
        3) mode="lidar" ;;
        4) mode="nav" ;;
        5) mode="minimal" ;;
        *) mode="all" ;;
    esac
    
    read -p "录制时长 (秒) [300]: " duration
    duration=${duration:-300}
    
    echo -e "${GREEN}开始录制...${NC}"
    bash "$SCRIPT_DIR/record_sensors.sh" -m "$mode" -d "$duration"
}

# 运行评估
run_evaluation() {
    echo -e "${GREEN}运行算法评估...${NC}"
    
    cd "$SCRIPT_DIR"
    python3 evaluate_algorithm.py
}

# 查看传感器状态
check_sensors() {
    echo -e "${GREEN}检查传感器状态...${NC}"
    bash "$ENV_DIR/sensor_monitor.sh"
}

# 查看话题列表
list_topics() {
    echo -e "${GREEN}Gazebo 话题列表:${NC}"
    gz topic -l | grep wamv
    
    echo ""
    echo -e "${GREEN}ROS 2 话题列表:${NC}"
    ros2 topic list 2>/dev/null | grep -E "wamv|gps|imu|lidar|camera" || echo "  (需要启动ROS桥接)"
}

# 清理进程
cleanup() {
    echo -e "${YELLOW}清理进程...${NC}"
    pkill -f "gz sim" 2>/dev/null || true
    pkill -f "ros2" 2>/dev/null || true
    pkill -f "vrx_perception_planning_panel" 2>/dev/null || true
    echo -e "${GREEN}✓ 清理完成${NC}"
}

# 主循环
main() {
    print_banner
    check_dependencies
    
    while true; do
        print_menu
        read -p "请输入选项: " choice
        echo ""
        
        case $choice in
            1)
                start_simulation
                sleep 3
                start_control_panel
                echo -e "${GREEN}按 Enter 键继续...${NC}"
                read
                ;;
            2)
                start_simulation
                echo -e "${YELLOW}按 Ctrl+C 停止仿真${NC}"
                wait
                ;;
            3)
                start_control_panel
                echo -e "${YELLOW}按 Ctrl+C 退出${NC}"
                wait
                ;;
            4)
                start_waypoint_mission
                ;;
            5)
                start_recording
                ;;
            6)
                run_evaluation
                echo -e "${GREEN}按 Enter 键继续...${NC}"
                read
                ;;
            7)
                check_sensors
                echo -e "${GREEN}按 Enter 键继续...${NC}"
                read
                ;;
            8)
                list_topics
                echo -e "${GREEN}按 Enter 键继续...${NC}"
                read
                ;;
            0)
                cleanup
                echo -e "${GREEN}再见！${NC}"
                exit 0
                ;;
            *)
                echo -e "${RED}无效选项${NC}"
                ;;
        esac
        
        echo ""
    done
}

# 处理 Ctrl+C
trap cleanup SIGINT

# 运行
main "$@"
