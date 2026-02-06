# MASS 多源协同感知与动态认知系统

## Maritime Autonomous Surface Ships Multi-Source Collaborative Perception System

基于博士研究计划书《复杂海况下海上自主水面船舶多源协同感知与动态认知方法研究》开发的仿真研究平台。

---

## 📋 项目概述

本系统针对海上自主水面船舶(MASS)在复杂海况下的感知需求，实现了以下核心功能：

### 1. 多源传感器融合 (Multi-Sensor Fusion)
- **支持传感器**: LiDAR、毫米波雷达、视觉相机
- **可信度建模**: 根据天气、海况、距离动态计算传感器可信度
- **自适应融合**: 基于Dempster-Shafer证据理论的多源数据融合

### 2. 环境风险栅格地图 (Risk Grid Map)
- **三状态建模**: 目标存在(Occupied)、目标不存在(Free)、不确定(Unknown)
- **证据累积**: 时序证据融合与时间衰减
- **风险评估**: 5级风险等级可视化

### 3. 动态目标辨识 (Dynamic Target Identification)
- **海浪识别**: 基于频率、方差、周期性的海浪特征分析
- **目标跟踪**: 运动学约束验证，轨迹连续性判断
- **状态分类**: CONFIRMED、CANDIDATE、WAVE、UNKNOWN

### 4. 通信受限数据压缩 (Communication-Constrained Compression)
- **信息价值评估**: 基于证据熵的关键信息筛选
- **自适应压缩**: 优先传输高风险、高不确定性区域
- **增量更新**: 只传输变化显著的数据

---

## 🏗️ 系统架构

```
┌─────────────────────────────────────────────────────────────┐
│                    MASS Perception System                    │
├─────────────────────────────────────────────────────────────┤
│                                                              │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐      │
│  │   LiDAR      │  │    Radar     │  │   Camera     │      │
│  │  传感器      │  │   传感器     │  │   传感器     │      │
│  └──────┬───────┘  └──────┬───────┘  └──────┬───────┘      │
│         │                 │                 │               │
│         └────────────┬────┴────────────────┘               │
│                      ▼                                      │
│  ┌─────────────────────────────────────────────────────┐   │
│  │         Sensor Fusion Node (传感器融合)             │   │
│  │  • 传感器退化建模 • BPA生成 • D-S证据融合          │   │
│  └──────────────────────┬──────────────────────────────┘   │
│                         ▼                                   │
│  ┌─────────────────────────────────────────────────────┐   │
│  │         Risk Grid Map (环境风险栅格地图)            │   │
│  │  • 栅格更新 • 射线投影 • 时间衰减 • 风险等级      │   │
│  └──────────────────────┬──────────────────────────────┘   │
│                         ▼                                   │
│  ┌─────────────────────────────────────────────────────┐   │
│  │     Target Identification (动态目标辨识)            │   │
│  │  • 海浪分析 • 时序特征 • 运动学验证 • 目标跟踪    │   │
│  └──────────────────────┬──────────────────────────────┘   │
│                         ▼                                   │
│  ┌─────────────────────────────────────────────────────┐   │
│  │      Data Compression (通信受限数据压缩)            │   │
│  │  • 证据熵评估 • 关键信息筛选 • 增量压缩           │   │
│  └─────────────────────────────────────────────────────┘   │
│                                                              │
└─────────────────────────────────────────────────────────────┘
```

---

## 📦 安装与编译

### 依赖项
- ROS2 Humble
- Gazebo Garden
- Eigen3
- PCL
- OpenCV

### 编译
```bash
cd ~/vrx_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mass_perception --merge-install
source install/setup.bash
```

---

## 🚀 使用方法

### 方法1: 使用Launch文件
```bash
cd ~/vrx_ws
source install/setup.bash
ros2 launch mass_perception mass_perception.launch.py \
    weather_condition:=0 \
    sea_state:=2 \
    bandwidth_limit:=10000
```

### 方法2: 使用控制面板
```bash
python3 ~/vrx_ws/zihao_env/scripts/mass_perception_panel.py
```

### 方法3: 单独运行节点
```bash
# 传感器融合节点
ros2 run mass_perception sensor_fusion_node

# 目标辨识节点  
ros2 run mass_perception target_identification_node

# 数据压缩节点
ros2 run mass_perception data_compression_node
```

---

## 🧠 深度学习感知扩展（预留真实视频测试）

深度学习部分使用 `zihao_env` 中的 `mass_dl_perception_node.py`，默认订阅仿真相机，
并发布检测结果与可视化图像，后续可直接切换到真实视频输入。

```bash
cd ~/vrx_ws && source install/setup.bash
python3 ~/vrx_ws/zihao_env/scripts/mass_dl_perception_node.py \
  --config ~/vrx_ws/zihao_env/configs/mass_dl_config.yaml
```

如需真实视频测试，先将视频发布为 ROS 话题：
```bash
python3 ~/vrx_ws/zihao_env/scripts/video_input_publisher.py \
  --video /path/to/real_video.mp4 \
  --topic /mass/real_video/image_raw --fps 15 --loop
```

然后在 `mass_dl_config.yaml` 中将输入话题修改为 `/mass/real_video/image_raw`。

---

## 📊 发布的话题

| 话题名称 | 消息类型 | 说明 |
|---------|---------|------|
| `/mass/risk_grid_map` | `OccupancyGrid` | 环境风险栅格地图 |
| `/mass/risk_visualization` | `MarkerArray` | 风险可视化标记 |
| `/mass/fusion_uncertainty` | `Float64` | 融合不确定性统计 |
| `/mass/confirmed_targets` | `PoseArray` | 确认目标列表 |
| `/mass/target_markers` | `MarkerArray` | 目标可视化 |
| `/mass/target_stats` | `String` | 目标统计信息 |
| `/mass/compressed_data` | `ByteMultiArray` | 压缩数据包 |
| `/mass/compression_stats` | `String` | 压缩统计信息 |

---

## ⚙️ 参数配置

### 环境条件
- `weather_condition`: 0=晴朗, 1=轻雾, 2=浓雾, 3=雨, 4=大雨, 5=雪
- `sea_state`: 0-6 Douglas海况等级

### 栅格地图
- `grid_width`: 地图宽度(米), 默认200
- `grid_height`: 地图高度(米), 默认200
- `grid_resolution`: 分辨率(米), 默认1.0

### 目标辨识
- `confirmation_threshold`: 确认目标所需帧数, 默认5
- `loss_threshold`: 丢失目标帧数阈值, 默认10
- `algorithm_level`: 算法迭代级别(1-3), 默认3

### 数据压缩
- `max_cells`: 最大传输栅格数, 默认100
- `max_targets`: 最大传输目标数, 默认20
- `bandwidth_limit`: 带宽限制(B/s), 默认10000
- `compression_level`: 通信迭代级别(1-3), 默认3

---

## 🔬 核心算法

### Dempster-Shafer证据理论

基本概率分配(BPA):
$$m(\{occupied\}) + m(\{free\}) + m(\{occupied, free\}) = 1$$

Dempster合成规则:
$$m_{12}(A) = \frac{1}{1-K} \sum_{B \cap C = A} m_1(B) \cdot m_2(C)$$

其中冲突因子:
$$K = \sum_{B \cap C = \emptyset} m_1(B) \cdot m_2(C)$$

### 证据熵

$$H = -\sum_{A} m(A) \log_2 m(A)$$

用于评估信息价值，高熵区域优先传输。

### 海浪识别特征

1. **频率特征**: 海浪周期2-10秒，对应高频振荡
2. **方差特征**: 海浪导致的占用概率方差约0.15-0.4
3. **周期性**: 海浪具有明显的时间周期性

---

## 📁 文件结构

```
mass_perception/
├── include/mass_perception/
│   ├── evidence_theory.hpp      # D-S证据理论
│   ├── grid_map.hpp             # 栅格地图
│   ├── sensor_models.hpp        # 传感器模型
│   ├── target_discriminator.hpp # 目标辨识
│   └── data_compression.hpp     # 数据压缩
├── src/
│   ├── evidence_theory.cpp
│   ├── grid_map.cpp
│   ├── sensor_models.cpp
│   ├── target_discriminator.cpp
│   ├── data_compression.cpp
│   ├── sensor_fusion_node.cpp   # 传感器融合节点
│   ├── grid_map_node.cpp        # 栅格地图节点
│   ├── target_identification_node.cpp  # 目标辨识节点
│   └── data_compression_node.cpp       # 数据压缩节点
├── launch/
│   └── mass_perception.launch.py
├── config/
│   └── mass_perception_params.yaml
├── CMakeLists.txt
├── package.xml
└── README.md
```

---

## 📚 参考文献

1. Ye J, et al. Deep learning in maritime autonomous surface ships: Current development and challenges[J]. Journal of Marine Science and Application, 2023.

2. Wang T, et al. On the use of the hybrid causal logic methodology in ship collision risk assessment[J]. Journal of Marine Science and Engineering, 2020.

3. Kendall A, Gal Y. What uncertainties do we need in bayesian deep learning for computer vision?[J]. Advances in neural information processing systems, 2017.

---

## 👨‍🎓 作者

**宋梓豪**
- 上海交通大学 船舶海洋与建筑工程学院
- 研究方向：船舶与海洋工程
- 导师：魏汉迪

---

## 📄 许可证

MIT License
