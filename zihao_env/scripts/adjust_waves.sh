#!/bin/bash
# ==============================================================================
# VRX 波浪参数调整脚本
# 可以实时调整波浪的大小、方向、周期
# ==============================================================================

set -e

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

echo -e "${CYAN}"
echo "╔═══════════════════════════════════════════════════╗"
echo "║        VRX 波浪参数调整工具                        ║"
echo "╚═══════════════════════════════════════════════════╝"
echo -e "${NC}"

print_current_params() {
    echo -e "${YELLOW}当前波浪参数:${NC}"
    gz topic -e -t /vrx/wavefield/parameters -n 1 2>/dev/null
}

set_wave_params() {
    local direction=$1
    local gain=$2
    local period=$3
    
    echo -e "${GREEN}设置波浪参数: 方向=$direction°, 增益=$gain, 周期=$period s${NC}"
    
    gz topic -t /vrx/wavefield/parameters -m gz.msgs.Param -p "params: {key: 'direction', value: {type: DOUBLE, double_value: $direction}}, params: {key: 'gain', value: {type: DOUBLE, double_value: $gain}}, params: {key: 'period', value: {type: DOUBLE, double_value: $period}}, params: {key: 'steepness', value: {type: DOUBLE, double_value: 0}}"
}

print_menu() {
    echo ""
    echo -e "${GREEN}预设波浪模式:${NC}"
    echo "  1) 平静海面 (gain=0.1, 几乎无波浪)"
    echo "  2) 轻微波浪 (gain=0.3)"
    echo "  3) 中等波浪 (gain=0.5) [当前]"
    echo "  4) 较大波浪 (gain=0.7)"
    echo "  5) 风暴级别 (gain=1.0)"
    echo ""
    echo "  6) 自定义参数"
    echo "  7) 查看当前参数"
    echo "  0) 退出"
    echo ""
}

while true; do
    print_menu
    read -p "请选择: " choice
    
    case $choice in
        1)
            set_wave_params 0 0.1 8
            echo "✓ 已设置为平静海面"
            ;;
        2)
            set_wave_params 30 0.3 6
            echo "✓ 已设置为轻微波浪"
            ;;
        3)
            set_wave_params 45 0.5 7
            echo "✓ 已设置为中等波浪"
            ;;
        4)
            set_wave_params 60 0.7 5
            echo "✓ 已设置为较大波浪"
            ;;
        5)
            set_wave_params 90 1.0 4
            echo "✓ 已设置为风暴级别"
            ;;
        6)
            read -p "波浪方向 (0-360°) [45]: " dir
            dir=${dir:-45}
            read -p "波浪增益 (0-1.0) [0.5]: " g
            g=${g:-0.5}
            read -p "波浪周期 (秒) [7]: " p
            p=${p:-7}
            set_wave_params $dir $g $p
            echo "✓ 已设置自定义参数"
            ;;
        7)
            print_current_params
            ;;
        0)
            echo "再见！"
            exit 0
            ;;
        *)
            echo "无效选项"
            ;;
    esac
done
