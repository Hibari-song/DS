#!/bin/bash
# VRX 项目自动检查脚本

echo "╔════════════════════════════════════════════════════════╗"
echo "║     VRX 多传感器融合验证平台 - 项目检查工具           ║"
echo "╚════════════════════════════════════════════════════════╝"

BASE_DIR="$HOME/vrx_ws/zihao_env"
SCRIPTS_DIR="$BASE_DIR/scripts"
CONFIGS_DIR="$BASE_DIR/configs"

PASS=0
FAIL=0

check_item() {
    if [ "$1" = "1" ]; then
        echo "  ✅ $2"
        PASS=$((PASS + 1))
    else
        echo "  ❌ $2"
        FAIL=$((FAIL + 1))
    fi
}

# 1. 目录结构检查
echo ""
echo "📁 [1/6] 检查目录结构..."
[ -d "$BASE_DIR" ] && check_item 1 "主目录 zihao_env/" || check_item 0 "主目录 zihao_env/"
[ -d "$SCRIPTS_DIR" ] && check_item 1 "脚本目录 scripts/" || check_item 0 "脚本目录 scripts/"
[ -d "$CONFIGS_DIR" ] && check_item 1 "配置目录 configs/" || check_item 0 "配置目录 configs/"
[ -f "$BASE_DIR/README.md" ] && check_item 1 "README.md" || check_item 0 "README.md"

# 2. PDCA核心脚本检查
echo ""
echo "📜 [2/6] 检查PDCA核心脚本..."
for script in spawn_targets gt_publisher sensor_degradation data_logger risk_grid target_tracker analyze_episode; do
    [ -f "$SCRIPTS_DIR/${script}.py" ] && check_item 1 "${script}.py" || check_item 0 "${script}.py"
done

# 3. 控制面板检查
echo ""
echo "🎮 [3/6] 检查控制面板..."
for script in vrx_simple_panel vrx_panel tracking_visualizer; do
    [ -f "$SCRIPTS_DIR/${script}.py" ] && check_item 1 "${script}.py" || check_item 0 "${script}.py"
done

# 4. 配置文件检查
echo ""
echo "⚙️ [4/6] 检查配置文件..."
[ -f "$CONFIGS_DIR/sensor_degradation.yaml" ] && check_item 1 "sensor_degradation.yaml" || check_item 0 "sensor_degradation.yaml"
[ -f "$CONFIGS_DIR/multi_sensor_config.yaml" ] && check_item 1 "multi_sensor_config.yaml" || check_item 0 "multi_sensor_config.yaml"
[ -d "$CONFIGS_DIR/scenarios" ] && check_item 1 "scenarios/" || check_item 0 "scenarios/"

# 5. Python语法检查
echo ""
echo "🐍 [5/6] 检查Python语法..."
cd "$SCRIPTS_DIR" 2>/dev/null || true
for script in spawn_targets gt_publisher target_tracker vrx_simple_panel; do
    if [ -f "${script}.py" ]; then
        if python3 -m py_compile "${script}.py" 2>/dev/null; then
            check_item 1 "${script}.py 语法正确"
        else
            check_item 0 "${script}.py 语法错误"
        fi
    fi
done

# 6. ROS2环境检查
echo ""
echo "🤖 [6/6] 检查ROS2环境..."
[ -f /opt/ros/humble/setup.bash ] && check_item 1 "ROS2 Humble 已安装" || check_item 0 "ROS2 Humble 未找到"
[ -f "$HOME/vrx_ws/install/setup.bash" ] && check_item 1 "VRX workspace 已编译" || check_item 0 "VRX workspace 未编译"

# 输出报告
echo ""
echo "╔════════════════════════════════════════════════════════╗"
echo "║                    检查报告                            ║"
echo "╠════════════════════════════════════════════════════════╣"
TOTAL=$((PASS + FAIL))
if [ $TOTAL -gt 0 ]; then
    PERCENT=$((PASS * 100 / TOTAL))
else
    PERCENT=0
fi
printf "║  ✅ 通过: %-3d                                         ║\n" $PASS
printf "║  ❌ 失败: %-3d                                         ║\n" $FAIL
printf "║  📊 完整度: %d%%                                       ║\n" $PERCENT
echo "╚════════════════════════════════════════════════════════╝"

if [ $FAIL -eq 0 ]; then
    echo ""
    echo "🎉 所有检查通过！项目可以正常使用。"
else
    echo ""
    echo "⚠️ 有 $FAIL 项检查未通过，请检查。"
fi

echo ""
echo "📝 快速启动:"
echo "   终端1: cd ~/vrx_ws && source install/setup.bash && ros2 launch vrx_gz competition.launch.py world:=sydney_regatta"
echo "   终端2: cd ~/vrx_ws && source install/setup.bash && python3 ~/vrx_ws/zihao_env/scripts/vrx_simple_panel.py"
