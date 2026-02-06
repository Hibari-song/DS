#!/bin/bash

# Source the workspace (relative to script location)
# This script is in zihao_env/run_env.sh, so install is in ../install
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
source $SCRIPT_DIR/../install/setup.bash

# Paths
CONFIG_PATH=$SCRIPT_DIR/configs/multi_sensor_config.yaml
URDF_PATH=$SCRIPT_DIR/configs/my_wamv.urdf
WORLD_PATH=$SCRIPT_DIR/configs/sydney_regatta_wavy_foggy.sdf

# Create output directory for urdf if it doesn't exist
mkdir -p $(dirname "$URDF_PATH")

echo "Generating URDF from $CONFIG_PATH..."
ros2 launch vrx_gazebo generate_wamv.launch.py component_yaml:=$CONFIG_PATH wamv_target:=$URDF_PATH

if [ $? -ne 0 ]; then
    echo "Failed to generate URDF"
    exit 1
fi

echo "URDF generated at $URDF_PATH"

echo "Launching VRX in Wavy Foggy Sydney Regatta world with custom sensor config..."
ros2 launch vrx_gz competition.launch.py world:=$WORLD_PATH urdf:=$URDF_PATH
