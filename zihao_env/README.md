# 🚢 VRX 多传感器融合验证平台

基于 ROS2 Humble + Gazebo Garden 的无人船多传感器融合算法验证环境。

---

## 📁 项目结构

```
~/vrx_ws/zihao_env/
├── README.md                          # 本文档
│
├── configs/                           # 配置文件
│   ├── multi_sensor_config.yaml       # 多传感器配置
│   ├── multi_sensor_config.xacro      # 传感器URDF配置
│   ├── my_wamv.urdf                   # WAM-V船模型
│   ├── sensor_degradation.yaml        # 传感器退化参数
│   ├── perception_planning_scenario.sdf # 感知规划场景
│   ├── sydney_regatta_wavy_foggy.sdf  # 恶劣天气场景
│   └── scenarios/
│       └── harbor.yaml                # 港口场景配置
│
├── scripts/                           # 核心脚本
│   │
│   ├── ===== 控制面板 =====
│   ├── vrx_simple_panel.py        # ⭐ 主控制面板 (推荐)
│   ├── vrx_panel.py               # 基础控制面板
│   ├── tracking_visualizer.py     # 跟踪可视化器
│   │
│   ├── ===== PDCA核心模块 =====
│   ├── spawn_targets.py           # A: 目标生成器
│   ├── gt_publisher.py            # B: 真值发布器
│   ├── sensor_degradation.py      # C: 传感器退化模拟
│   ├── data_logger.py             # D: 数据记录器
│   ├── risk_grid.py               # E: 风险网格计算
│   ├── target_tracker.py          # F: 目标跟踪器(卡尔曼滤波)
│   ├── analyze_episode.py         # G: 实验分析评估
│   │
│   ├── ===== 辅助脚本 =====
│   ├── quick_start.sh             # 快速启动
│   ├── run_full_pipeline.sh       # 完整流程
│   └── waypoint_manager.py        # 航点管理
│
├── outputs/                           # 输出目录
├── results/                           # 结果目录
└── recordings/                        # 录制目录
```

---

## 🚀 快速开始

### 步骤1: 启动 VRX 仿真环境

```bash
# 终端1
cd ~/vrx_ws
source install/setup.bash
ros2 launch vrx_gz competition.launch.py world:=sydney_regatta
```

等待约30秒，直到看到Gazebo窗口显示海面和WAM-V船。

### 步骤2: 启动控制面板

```bash
# 终端2
cd ~/vrx_ws
source install/setup.bash
python3 ~/vrx_ws/zihao_env/scripts/vrx_simple_panel.py
```

### 步骤3: 在控制面板中操作

1. 点击 **🚀 启动跟踪** - 自动生成目标并开始跟踪
2. 点击 **⬆️ 前进** - 控制船只在Gazebo中移动
3. 观察态势图中的目标(黄色)和跟踪结果(蓝色)

---

## 📋 控制面板功能

### vrx_simple_panel.py (推荐)

| 区域 | 功能 |
|------|------|
| 🚤 **船只控制** | 前进/后退/左转/右转/停止，推力滑块 |
| 🎯 **跟踪系统** | 启动/停止目标生成器和跟踪器 |
| 📍 **态势图** | 实时2D显示：船只位置、目标、跟踪、检测范围圈 |
| 📡 **传感器状态** | GPS/IMU/LiDAR/相机连接状态 |
| 📋 **目标列表** | 检测到的目标ID和距离 |
| 📜 **日志** | 操作记录 |

### 态势图图例

- 🟢 绿色三角 = WAM-V 船只
- 🟡 黄色圆点 = 真值目标
- 🔵 蓝色圈 = 跟踪结果
- 虚线圆 = 100m/200m 检测范围

---

## 📊 PDCA 模块说明

| 迭代 | 模块 | 脚本 | 功能 |
|:---:|------|------|------|
| A | 目标生成 | spawn_targets.py | 随机生成船/浮标/障碍物目标 |
| B | 真值发布 | gt_publisher.py | 发布目标真值到 /gt/targets |
| C | 传感器退化 | sensor_degradation.py | 模拟噪声/延迟/丢失 |
| D | 数据记录 | data_logger.py | 记录数据到CSV文件 |
| E | 风险网格 | risk_grid.py | 计算碰撞风险栅格 |
| F | 目标跟踪 | target_tracker.py | 卡尔曼滤波多目标跟踪 |
| G | 分析评估 | analyze_episode.py | 生成评估报告和图表 |

---

## 🎮 ROS2 话题

### 传感器话题 (VRX提供)

```
/wamv/sensors/gps/gps/fix                    # GPS
/wamv/sensors/imu/imu/data                   # IMU
/wamv/sensors/lidars/lidar_wamv_sensor/scan  # LiDAR
/wamv/sensors/cameras/front_left_camera_sensor/image_raw  # 相机
/wamv/pose                                   # 船位姿
```

### 跟踪话题 (本系统)

```
/gt/targets          # 真值目标 (JSON格式)
/tracker/targets     # 跟踪结果 (JSON格式)
/tracker/errors      # 跟踪误差
/scenario/targets    # 场景目标
```

### 控制话题

```
/wamv/thrusters/left/thrust   # 左推进器 (-1000~1000)
/wamv/thrusters/right/thrust  # 右推进器 (-1000~1000)
```

---

## 🔧 命令行使用

### 单独运行模块

```bash
cd ~/vrx_ws && source install/setup.bash

# 生成5个目标
python3 ~/vrx_ws/zihao_env/scripts/spawn_targets.py --num 5 --seed 42

# 启动真值发布
python3 ~/vrx_ws/zihao_env/scripts/gt_publisher.py

# 启动跟踪器
python3 ~/vrx_ws/zihao_env/scripts/target_tracker.py

# 查看跟踪结果
ros2 topic echo /tracker/targets --once
```

### 控制船只移动

```bash
# 前进
ros2 topic pub --once /wamv/thrusters/left/thrust std_msgs/msg/Float64 '{data: 300}'
ros2 topic pub --once /wamv/thrusters/right/thrust std_msgs/msg/Float64 '{data: 300}'

# 左转
ros2 topic pub --once /wamv/thrusters/left/thrust std_msgs/msg/Float64 '{data: -200}'
ros2 topic pub --once /wamv/thrusters/right/thrust std_msgs/msg/Float64 '{data: 200}'

# 停止
ros2 topic pub --once /wamv/thrusters/left/thrust std_msgs/msg/Float64 '{data: 0}'
ros2 topic pub --once /wamv/thrusters/right/thrust std_msgs/msg/Float64 '{data: 0}'
```

---

## 📝 数据格式

### /gt/targets (真值)

```json
{
  "timestamp": 1234567890.123,
  "targets": [
    {"id": "target_0", "type": "boat", "x": 100.5, "y": -50.3, "vx": 2.0, "vy": 1.0}
  ]
}
```

### /tracker/targets (跟踪)

```json
{
  "timestamp": 1234567890.123,
  "num_tracks": 5,
  "tracks": [
    {"track_id": "track_000", "x": 100.3, "y": -50.1, "vx": 1.9, "vy": 0.8, "uncertainty": 5.2}
  ]
}
```

---

## 🧪 完整测试流程

### 方法1: 使用控制面板 (推荐)

```bash
# 终端1: VRX仿真
cd ~/vrx_ws && source install/setup.bash
ros2 launch vrx_gz competition.launch.py world:=sydney_regatta

# 终端2: 控制面板
cd ~/vrx_ws && source install/setup.bash
python3 ~/vrx_ws/zihao_env/scripts/vrx_simple_panel.py
```

然后在面板中点击 "🚀 启动跟踪"。

### 方法2: 命令行

```bash
# 终端1: VRX仿真
cd ~/vrx_ws && source install/setup.bash
ros2 launch vrx_gz competition.launch.py world:=sydney_regatta

# 终端2: 目标生成
cd ~/vrx_ws && source install/setup.bash
python3 ~/vrx_ws/zihao_env/scripts/spawn_targets.py --num 5

# 终端3: 真值发布
cd ~/vrx_ws && source install/setup.bash
python3 ~/vrx_ws/zihao_env/scripts/gt_publisher.py

# 终端4: 跟踪器
cd ~/vrx_ws && source install/setup.bash
python3 ~/vrx_ws/zihao_env/scripts/target_tracker.py

# 终端5: 验证
cd ~/vrx_ws && source install/setup.bash
ros2 topic echo /tracker/targets
```

---

## 🧠 MASS 深度学习感知（预留真实视频测试）

本部分用于对齐科研计划书中的“深度学习 + 证据理论”路线，提供可运行的深度学习感知节点骨架，
并预留真实视频输入接口，后续仅需替换模型权重即可进行真实视频测试。

### 1) 启动深度学习感知节点（仿真相机）

```bash
cd ~/vrx_ws && source install/setup.bash
python3 ~/vrx_ws/zihao_env/scripts/mass_dl_perception_node.py \
  --config ~/vrx_ws/zihao_env/configs/mass_dl_config.yaml
```

默认输入话题：
```
/wamv/sensors/cameras/front_left_camera_sensor/image_raw
```

输出话题：
```
/mass/dl/detections
/mass/dl/annotated_image
```

### 2) 真实视频测试（预留）

将真实视频发布到 ROS 话题：
```bash
python3 ~/vrx_ws/zihao_env/scripts/video_input_publisher.py \
  --video /path/to/real_video.mp4 \
  --topic /mass/real_video/image_raw \
  --fps 15 --loop
```

然后让深度学习节点订阅真实视频话题（修改配置或直接替换输入话题）：
```bash
python3 ~/vrx_ws/zihao_env/scripts/mass_dl_perception_node.py \
  --config ~/vrx_ws/zihao_env/configs/mass_dl_config.yaml
```

在 `mass_dl_config.yaml` 中将：
```
topics.input_image: /mass/real_video/image_raw
```

---

## 🛠️ 故障排除

| 问题 | 解决方案 |
|------|---------|
| VRX启动失败 | 确保执行了 `source install/setup.bash` |
| Gazebo看不到船 | 等待30秒完全加载，或用鼠标滚轮缩小视图 |
| 传感器无数据 | 运行 `ros2 topic list` 检查话题是否存在 |
| 面板无响应 | `pkill -f vrx_simple_panel` 后重启 |
| 跟踪数为0 | 确保先启动 spawn_targets 和 gt_publisher |

### 清理所有进程

```bash
pkill -f "spawn_targets\|gt_publisher\|target_tracker\|vrx_simple_panel"
```

---

## ⚙️ 环境要求

- Ubuntu 22.04
- ROS2 Humble
- Gazebo Garden (gz-sim 7)
- VRX 仿真包
- Python 3.10+
- tkinter

---

**作者**: zihao  
**更新**: 2026-01-31
