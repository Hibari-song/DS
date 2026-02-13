#!/bin/bash
# 启动中文可视化界面 - 信号隔离版本
trap '' INT  # 忽略SIGINT
source /opt/ros/humble/setup.bash
source /home/zihao/vrx_ws/install/setup.bash
export DISPLAY=:1
exec python3 /home/zihao/vrx_ws/src/mass_perception/scripts/mass_viz_chinese.py
