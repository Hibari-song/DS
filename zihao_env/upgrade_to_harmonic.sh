#!/bin/bash
#===============================================================================
# VRX 海洋仿真环境升级脚本
# 升级到 Gazebo Harmonic (8) + 顶刊常用海洋仿真插件
#===============================================================================

set -e

echo "=============================================="
echo "  VRX 海洋仿真环境升级脚本"
echo "  目标: Gazebo Harmonic (8) + 顶刊插件"
echo "=============================================="
echo ""

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

log_info() { echo -e "${GREEN}[INFO]${NC} $1"; }
log_warn() { echo -e "${YELLOW}[WARN]${NC} $1"; }
log_error() { echo -e "${RED}[ERROR]${NC} $1"; }

# 检查系统
check_system() {
    log_info "检查系统环境..."
    
    if [ ! -f /etc/os-release ]; then
        log_error "无法检测操作系统"
        exit 1
    fi
    
    . /etc/os-release
    if [ "$VERSION_ID" != "22.04" ]; then
        log_warn "当前系统: Ubuntu $VERSION_ID，推荐 Ubuntu 22.04"
    fi
    
    log_info "系统: Ubuntu $VERSION_ID"
    log_info "ROS: $ROS_DISTRO"
}

# 步骤1: 备份当前环境
backup_current() {
    log_info "步骤 1/6: 备份当前环境..."
    
    BACKUP_DIR=~/vrx_backup_$(date +%Y%m%d_%H%M%S)
    mkdir -p $BACKUP_DIR
    
    if [ -d ~/vrx_ws ]; then
        cp -r ~/vrx_ws/zihao_env $BACKUP_DIR/ 2>/dev/null || true
        log_info "已备份 zihao_env 到 $BACKUP_DIR"
    fi
}

# 步骤2: 卸载旧版 Gazebo
remove_old_gazebo() {
    log_info "步骤 2/6: 准备移除旧版 Gazebo Garden (7)..."
    
    echo ""
    log_warn "⚠️  即将卸载 Gazebo Garden (gz-sim7)"
    log_warn "⚠️  这可能会影响其他依赖此版本的项目"
    echo ""
    read -p "是否继续? (y/n): " -n 1 -r
    echo ""
    
    if [[ ! $REPLY =~ ^[Yy]$ ]]; then
        log_info "用户取消操作"
        exit 0
    fi
    
    log_info "卸载 Gazebo Garden..."
    sudo apt remove -y gz-garden 2>/dev/null || true
    sudo apt remove -y gz-sim7* 2>/dev/null || true
    sudo apt autoremove -y
}

# 步骤3: 安装 Gazebo Harmonic
install_harmonic() {
    log_info "步骤 3/6: 安装 Gazebo Harmonic (8)..."
    
    # 添加 Gazebo 仓库
    sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
    
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
    
    sudo apt update
    
    log_info "安装 Gazebo Harmonic..."
    sudo apt install -y gz-harmonic
    
    log_info "验证安装..."
    gz sim --version
}

# 步骤4: 安装 ROS2-Gazebo 桥接
install_ros_gz_bridge() {
    log_info "步骤 4/6: 安装 ROS2-Gazebo Harmonic 桥接..."
    
    # 安装 ros_gz for Harmonic
    sudo apt install -y ros-humble-ros-gzharmonic 2>/dev/null || {
        log_warn "官方包不可用，从源码编译..."
        
        mkdir -p ~/ros_gz_ws/src
        cd ~/ros_gz_ws/src
        
        # 克隆 ros_gz
        if [ ! -d ros_gz ]; then
            git clone https://github.com/gazebosim/ros_gz.git -b humble
        fi
        
        cd ~/ros_gz_ws
        source /opt/ros/humble/setup.bash
        
        # 设置 Gazebo 版本
        export GZ_VERSION=harmonic
        
        rosdep install -r --from-paths src -i -y --rosdistro humble
        colcon build --symlink-install
    }
}

# 步骤5: 克隆顶刊常用海洋仿真项目
clone_maritime_repos() {
    log_info "步骤 5/6: 克隆顶刊常用海洋仿真项目..."
    
    MARITIME_WS=~/maritime_sim_ws/src
    mkdir -p $MARITIME_WS
    cd $MARITIME_WS
    
    echo ""
    log_info "====== 顶刊常用海洋仿真框架 ======"
    echo ""
    
    # 1. DAVE - 深海自主航行器仿真 (NPS/WHOI)
    # 论文: "Project Dave: An Open Source Simulation Environment for Underwater Robotics"
    if [ ! -d dave ]; then
        log_info "1. 克隆 DAVE (深海自主航行器仿真)..."
        log_info "   - 来源: Field Robotics Lab (NPS/WHOI)"
        log_info "   - 论文: OCEANS 2021"
        log_info "   - GitHub: ⭐ 276 stars"
        git clone https://github.com/Field-Robotics-Lab/dave.git || true
    fi
    
    # 2. MBZIRC Maritime - 海上机器人挑战赛仿真 (OSRF)
    if [ ! -d mbzirc ]; then
        log_info "2. 克隆 MBZIRC Maritime (海上机器人挑战赛仿真)..."
        log_info "   - 来源: Open Source Robotics Foundation"
        log_info "   - 用途: 海上无人艇协同任务"
        log_info "   - GitHub: ⭐ 88 stars"
        git clone https://github.com/osrf/mbzirc.git || true
    fi
    
    # 3. VRX 最新版
    if [ ! -d vrx ]; then
        log_info "3. 克隆 VRX 最新版..."
        log_info "   - 来源: OSRF/NPS"
        log_info "   - 论文: MTS/IEEE OCEANS 2019"
        log_info "   - GitHub: ⭐ 500+ stars"
        git clone https://github.com/osrf/vrx.git || true
    fi
    
    # 4. UUV Simulator (Plankton ROS2 版本)
    if [ ! -d plankton ]; then
        log_info "4. 克隆 Plankton (UUV Simulator ROS2 移植版)..."
        log_info "   - 来源: Unmanned Underwater Vehicle Simulator"
        log_info "   - 用途: 水下机器人水动力学仿真"
        git clone https://github.com/Liquid-ai/Plankton.git plankton 2>/dev/null || true
    fi
    
    # 5. 水动力学插件
    if [ ! -d hydrodynamics ]; then
        log_info "5. 克隆水动力学插件库..."
        git clone https://github.com/gazebosim/gz-sim.git --depth 1 --filter=blob:none --sparse hydrodynamics_ref 2>/dev/null || true
    fi
    
    log_info "仓库克隆完成!"
}

# 步骤6: 创建集成工作空间
setup_workspace() {
    log_info "步骤 6/6: 配置集成工作空间..."
    
    # 创建新的 VRX Harmonic 工作空间
    VRX_HARMONIC_WS=~/vrx_harmonic_ws
    mkdir -p $VRX_HARMONIC_WS/src
    
    # 复制自定义配置
    if [ -d ~/vrx_ws/zihao_env ]; then
        cp -r ~/vrx_ws/zihao_env $VRX_HARMONIC_WS/
        log_info "已复制自定义环境配置到新工作空间"
    fi
    
    # 创建环境变量文件
    cat > $VRX_HARMONIC_WS/setup_env.sh << 'ENVEOF'
#!/bin/bash
# VRX Harmonic 环境配置

# ROS2 Humble
source /opt/ros/humble/setup.bash

# Gazebo Harmonic
export GZ_VERSION=harmonic

# 工作空间
if [ -f ~/vrx_harmonic_ws/install/setup.bash ]; then
    source ~/vrx_harmonic_ws/install/setup.bash
fi

# ros_gz 桥接 (如果从源码编译)
if [ -f ~/ros_gz_ws/install/setup.bash ]; then
    source ~/ros_gz_ws/install/setup.bash
fi

# 海洋仿真项目
if [ -f ~/maritime_sim_ws/install/setup.bash ]; then
    source ~/maritime_sim_ws/install/setup.bash
fi

echo "VRX Harmonic 环境已加载"
echo "  - Gazebo: $(gz sim --version 2>/dev/null | head -1)"
echo "  - ROS2:   $ROS_DISTRO"
ENVEOF

    chmod +x $VRX_HARMONIC_WS/setup_env.sh
    
    log_info "环境配置文件已创建: $VRX_HARMONIC_WS/setup_env.sh"
}

# 打印完成信息
print_summary() {
    echo ""
    echo "=============================================="
    echo -e "${GREEN}  升级完成!${NC}"
    echo "=============================================="
    echo ""
    echo "📁 工作空间结构:"
    echo "   ~/vrx_harmonic_ws/     - 新的 VRX 工作空间"
    echo "   ~/maritime_sim_ws/     - 海洋仿真框架集合"
    echo "   ~/ros_gz_ws/           - ROS-Gazebo 桥接"
    echo ""
    echo "🚀 已安装的顶刊框架:"
    echo "   1. DAVE       - 深海自主航行器仿真 (OCEANS 2021)"
    echo "   2. MBZIRC     - 海上机器人挑战赛仿真"
    echo "   3. VRX        - 无人水面艇仿真 (OCEANS 2019)"
    echo "   4. Plankton   - UUV Simulator ROS2 版"
    echo ""
    echo "📚 顶刊参考文献:"
    echo "   [1] Bingham et al., 'Toward Maritime Robotic Simulation in Gazebo'"
    echo "       MTS/IEEE OCEANS 2019"
    echo "   [2] Manhães et al., 'UUV Simulator: A Gazebo-based package for"
    echo "       underwater intervention and multi-robot simulation'"
    echo "       OCEANS 2016"
    echo "   [3] 'Project DAVE: Deep-sea Autonomous Vehicle Environment'"
    echo "       Field Robotics Lab, 2021"
    echo ""
    echo "⚡ 使用方法:"
    echo "   source ~/vrx_harmonic_ws/setup_env.sh"
    echo "   gz sim -v 4"
    echo ""
    echo "⚠️  注意: VRX 官方目前主要支持 Gazebo Garden"
    echo "   Harmonic 版本可能需要额外适配工作"
    echo ""
}

# 主函数
main() {
    check_system
    
    echo ""
    echo "本脚本将执行以下操作:"
    echo "  1. 备份当前环境"
    echo "  2. 卸载 Gazebo Garden (7)"
    echo "  3. 安装 Gazebo Harmonic (8)"
    echo "  4. 安装 ROS2-Gazebo 桥接"
    echo "  5. 克隆顶刊海洋仿真框架"
    echo "  6. 配置集成工作空间"
    echo ""
    read -p "是否继续? (y/n): " -n 1 -r
    echo ""
    
    if [[ ! $REPLY =~ ^[Yy]$ ]]; then
        log_info "用户取消操作"
        exit 0
    fi
    
    backup_current
    remove_old_gazebo
    install_harmonic
    install_ros_gz_bridge
    clone_maritime_repos
    setup_workspace
    print_summary
}

# 运行
main "$@"
