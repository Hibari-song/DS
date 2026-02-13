# MASS 多源协同感知系统 — 项目全景 & 续作 Prompt

## 一、项目总结

### 1. 项目信息
- **项目名称**: MASS (Maritime Autonomous Surface Ships) 复杂海况下海上自主水面船舶多源协同感知与动态认知系统
- **作者**: 宋梓豪 (songzihao@sjtu.edu.cn), 上海交通大学
- **技术栈**: ROS2 Humble + Gazebo Garden + VRX 仿真平台
- **语言**: C++17 (核心算法) + Python3 (可视化)
- **依赖**: Eigen3, PCL, OpenCV, rclcpp, matplotlib, numpy

### 2. 工作区结构
```
/home/zihao/vrx_ws/                          # 主工作区
├── src/
│   ├── mass_perception/                      # ★核心包 (5381行代码)
│   │   ├── CMakeLists.txt                   # (215行) ament_cmake 构建, C++17
│   │   ├── package.xml                      # (53行) ROS2依赖声明
│   │   ├── config/
│   │   │   └── mass_perception_params.yaml  # (153行) 全部参数配置
│   │   ├── launch/
│   │   │   └── mass_perception.launch.py    # (334行) 启动文件, 参数化
│   │   ├── include/mass_perception/
│   │   │   ├── evidence_theory.hpp          # (308行) D-S证据理论: BPA结构体, 自适应融合, 冲突消解, 时间衰减
│   │   │   ├── grid_map.hpp                 # (289行) 风险栅格地图: GridCell, RiskGridMap, Bresenham射线更新
│   │   │   ├── sensor_models.hpp            # (353行) 传感器模型: LiDAR/Radar/Camera退化建模, 天气/海况影响
│   │   │   ├── target_discriminator.hpp     # (434行) 目标辨识: 波浪vs真目标, 时序分析, 稳定性评分
│   │   │   └── data_compression.hpp         # (457行) 通信压缩: 证据熵信息价值, 有损/无损量化
│   │   ├── src/
│   │   │   ├── sensor_fusion_node.cpp       # (1227行) ★主节点: 多源融合, PointCloud2 z高度波浪过滤
│   │   │   ├── target_identification_node.cpp# (402行) 目标识别节点
│   │   │   ├── data_compression_node.cpp    # (344行) 数据压缩节点
│   │   │   ├── grid_map_node.cpp            # (202行) 栅格地图独立节点
│   │   │   ├── evidence_theory.cpp          # (13行) 库入口
│   │   │   ├── grid_map.cpp                 # (13行) 库入口
│   │   │   ├── sensor_models.cpp            # (13行) 库入口
│   │   │   └── target_discriminator.cpp     # (13行) 库入口
│   │   └── scripts/
│   │       └── mass_viz_chinese.py          # (545行) ★中文可视化: 50x50风险栅格, A*路径规划, BPA显示
│   ├── vrx/                                 # VRX 仿真平台 (第三方)
│   │   └── vrx_gz/
│   │       ├── worlds/                      # 仿真世界 (sydney_regatta等)
│   │       └── models/                      # 模型 (浮标/障碍物/平台等)
│   └── vrx_tracker/                         # 多目标跟踪包
├── build/                                   # 编译输出
├── install/                                 # 安装输出
└── log/                                     # 日志
```

### 3. 核心算法架构

```
LiDAR PointCloud2 ──→ z高度波浪过滤 ──→ BPA生成 ──┐
LiDAR LaserScan  ──→ 距离启发式过滤  ──→ BPA生成 ──┤
Radar(未启用)    ──→ 可信度建模     ──→ BPA生成 ──┼──→ D-S自适应融合 ──→ 风险栅格地图 ──→ 可视化
Camera(未启用)   ──→ 语义分类      ──→ BPA生成 ──┘        ↓                    ↓
                                                    时间衰减+冲突消解      目标识别+跟踪
                                                         ↓                    ↓
                                                    通信压缩 ──→ 带宽受限数据传输
```

### 4. 当前运行状态
- **VRX Gazebo**: sydney_regatta 世界, WAM-V 船舶, PMS波浪模型
- **sensor_fusion_node**: prefer_scan=false, 使用PointCloud2 z高度过滤
  - 波浪过滤: z ∈ [-0.5, 1.5]m 标记为水面 (每帧~760点被过滤)
  - 真障碍物: z > 1.5m (每帧~2200点)
  - 栅格: 400x400m, 分辨率2.0m, 200x200 cells
- **可视化**: matplotlib 中文UI, 50x50 BPA栅格, A*安全路径, spin_once timer驱动

### 5. 已解决的问题
| 问题 | 原因 | 修复 |
|------|------|------|
| 全部显示"未知" | 栅格origin(-2000,-2000)在船外 | auto-center: origin = -width/2 |
| 死锁卡住 | publishVisualization双重锁 | snapshot融合+移除外层锁 |
| 波浪误识别为障碍物 | LaserScan无z信息 | 改用PointCloud2+z高度过滤 |
| 可视化收不到数据 | threading.Thread+GIL | 改用matplotlib timer+spin_once |
| NumPy版本冲突 | numpy 2.2.6不兼容 | 降级到1.26.4 |
| Pose类型不匹配 | /wamv/pose是TFMessage | 改poseCallback解析TFMessage |

### 6. 编译与运行命令
```bash
# 编译
cd ~/vrx_ws && source /opt/ros/humble/setup.bash && colcon build --packages-select mass_perception --merge-install

# 启动VRX仿真
ros2 launch vrx_gz competition.launch.py world:=sydney_regatta headless:=false

# 启动感知系统
ros2 launch mass_perception mass_perception.launch.py \
  radar_enabled:=false camera_enabled:=false prefer_scan:=false \
  algorithm_level:=3 grid_width:=400.0 grid_height:=400.0 \
  grid_resolution:=2.0 fusion_update_rate:=2.0

# 启动中文可视化
DISPLAY=:1 python3 ~/vrx_ws/src/mass_perception/scripts/mass_viz_chinese.py
```

---

---

## 二、续作 Prompt

> **使用方式**: 复制下方整段文字（从"你是一个ROS2…"到末尾），粘贴到新的 Copilot Agent 对话框中即可。

---

你是一个ROS2+Gazebo仿真与感知算法专家。我是宋梓豪(上海交通大学)，正在开发"复杂海况下海上自主水面船舶(MASS)多源协同感知与动态认知系统"。这是一个大项目，包含多个任务，请逐步完成。

## 项目环境
- 系统: Ubuntu 22.04, ROS2 Humble, Gazebo Garden
- 工作区: /home/zihao/vrx_ws/
- 核心包: /home/zihao/vrx_ws/src/mass_perception/ (C++17, ~5400行)
- VRX仿真: /home/zihao/vrx_ws/src/vrx/ (sydney_regatta世界)
- 备份目录: /home/zihao/DS/
- Python环境: 系统Python3.10, numpy==1.26.4, matplotlib==3.5.1

## ⚡ 开发效率指南 (重要!)
**优先使用Python开发和验证，最后再移植到C++**。理由:
1. C++ sensor_fusion_node.cpp 每次编译需要 **80秒**，调试效率极低
2. Python rclpy 节点可以**秒级修改、即时运行**，无需编译
3. 推荐流程:
   - **原型验证**: 用Python rclpy写独立节点，订阅传感器话题，快速验证算法
   - **可视化调试**: 用matplotlib实时显示中间结果
   - **算法确认**: Python验证正确后，再移植关键路径到C++
4. 已有Python可视化框架: mass_viz_chinese.py (545行)，可以在此基础上扩展
5. ROS2话题通信: Python/C++节点完全互通，可以混合使用
6. 深度学习相关(任务3): 直接用Python PyTorch开发，训练完导出ONNX再考虑C++推理

## 当前代码结构与状态

### 核心文件清单
| 文件 | 行数 | 功能 |
|------|------|------|
| `src/sensor_fusion_node.cpp` | 1227 | ★主节点: D-S多源融合, PointCloud2 z高度波浪过滤, BPA发布 |
| `include/evidence_theory.hpp` | 308 | BPA结构体、自适应D-S融合、冲突消解、时间衰减 |
| `include/grid_map.hpp` | 289 | 风险栅格地图、GridCell、Bresenham射线更新 |
| `include/sensor_models.hpp` | 353 | LiDAR/Radar/Camera退化模型, WeatherCondition, SeaState |
| `include/target_discriminator.hpp` | 434 | 波浪vs真目标辨识, TargetStatus, 时序稳定性 |
| `include/data_compression.hpp` | 457 | 通信受限压缩, 证据熵信息价值 |
| `src/target_identification_node.cpp` | 402 | 目标确认/丢失跟踪节点 |
| `src/data_compression_node.cpp` | 344 | 带宽受限数据传输节点 |
| `scripts/mass_viz_chinese.py` | 545 | ★中文可视化: 50x50 BPA栅格, A*路径, matplotlib timer |
| `launch/mass_perception.launch.py` | 334 | 参数化启动文件 |
| `config/mass_perception_params.yaml` | 153 | 全部参数配置 |

### 当前运行状态
- **VRX Gazebo**: sydney_regatta 世界 (只有海面和WAM-V，**没有障碍物**)
- **sensor_fusion_node**: prefer_scan=false, PointCloud2波浪过滤 (z∈[-0.5,1.5]m)
  - 每帧30000点: ~2200障碍物点, ~760水面过滤, 其余无效/远处
  - 栅格: 400×400m, 分辨率2.0m, 200×200 cells, origin自动居中
- **可视化**: DISPLAY=:1, matplotlib timer + rclpy.spin_once 驱动
- **ROS2话题**:
  - `/mass/bpa_grid` (Float32MultiArray): 50×50局部BPA栅格, 2Hz
  - `/mass/sensor_health` (String): 传感器健康状态
  - `/mass/fused_grid` (OccupancyGrid): 全局融合栅格
  - `/wamv/sensors/lidars/lidar_wamv_sensor/points` (PointCloud2): 30000点/帧
  - `/wamv/sensors/lidars/lidar_wamv_sensor/scan` (LaserScan): 1875束/帧
  - `/wamv/pose` (tf2_msgs/TFMessage): **注意不是PoseStamped!**

### VRX可用模型
目录: `/home/zihao/vrx_ws/src/vrx/vrx_gz/models/`
- 浮标: robotx_light_buoy_rgy, robotx_light_buoy_rbg, robotx_light_buoy_bgr 等 (12种颜色)
- 船只: roboboat01, roboboat02
- 建筑: dock_2022, dock_block_4x4, platform, articulated_platform
- 航行: obstacle_course, short_navigation_course_0~5, entrance_exit
- 其他: coast_waves, symbol_triangle, placard_2022

### sensor_models.hpp 已有的天气/海况枚举
```cpp
enum class WeatherCondition { CLEAR, LIGHT_FOG, DENSE_FOG, RAIN, HEAVY_RAIN, SNOW };
enum class SeaState { CALM=0, SMOOTH=1, SLIGHT=2, MODERATE=3, ROUGH=4, VERY_ROUGH=5, HIGH=6 };
```
launch参数: `weather_condition` (0-5), `sea_state` (0-6)

## 接下来要做的任务 (按优先级)

### 任务1: 在VRX仿真中添加多种障碍物 🔴高优先级
目前场景空空如也。需要:
1. 创建自定义世界文件 (基于sydney_regatta + 添加障碍物)
2. 在WAM-V周围50-200m范围内放置**分散的、不太密集的**障碍物:
   - 浮标: 3-5个散布不同方向
   - 其他船只: 2-3个静态目标
   - 码头/平台: 1-2个大型固定障碍物
3. 障碍物间距 ≥ 30-50m，不要堆在一起
4. 高度必须 > 1.5m (高于波浪过滤阈值)
5. 启动仿真验证LiDAR能检测到这些障碍物

### 任务2: 添加恶劣天气效果 🔴高优先级
在Gazebo中模拟:
1. **浓雾**: Gazebo scene fog设置, 能见度50-100m
2. **雨天**: 粒子效果 + LiDAR噪声增加
3. **雪天**: 粒子效果 + 传感器严重退化
4. sensor_models.hpp已有天气退化建模，需要:
   a) Gazebo视觉天气效果 (SDF fog/particle)
   b) 传感器数据退化模拟 (加噪声/丢点)
   c) 感知算法通过weather_condition参数自动适配
5. **建议用Python节点**做传感器退化模拟: 订阅原始PointCloud2 → 加噪声/随机丢点 → 重新发布

### 任务3: 波浪-障碍物深度学习辨别 🟡中优先级
当前用z高度阈值(启发式)，升级为:
1. **用Python收集训练数据**: 订阅PointCloud2，标注波浪点vs障碍物点
2. **用PyTorch训练**: 轻量级点云分类 (PointNet-lite)
3. 特征: 局部几何(法线、曲率)、时序稳定性、强度分布
4. **Python rclpy推理节点**: 实时分类，发布过滤后的点云
5. 最后才考虑C++ ONNX推理集成
6. target_discriminator.hpp已有TargetStatus框架

### 任务4: 多传感器启用 🟡中优先级
1. Camera: VRX有4个摄像头，做语义分割 (Python + 预训练模型)
2. Radar: VRX无雷达，用Python模拟雷达数据节点
3. 多源D-S融合: 融合LiDAR+Camera+Radar的BPA

### 任务5: 可视化增强 🟢低优先级
1. 障碍物标签和分类结果显示
2. 各传感器独立感知结果对比
3. 天气状态实时显示
4. 性能指标面板 (检测率、虚警率、延迟)

## 编译运行命令
```bash
# === C++编译 (仅修改C++代码时需要, 约80秒) ===
cd ~/vrx_ws && source /opt/ros/humble/setup.bash && colcon build --packages-select mass_perception --merge-install

# === 启动VRX仿真 (需改为带障碍物的世界) ===
setsid ros2 launch vrx_gz competition.launch.py world:=sydney_regatta headless:=false > /tmp/vrx.log 2>&1 &
# 等待15-20秒让Gazebo完全启动

# === 启动C++感知节点 ===
source ~/vrx_ws/install/setup.bash
setsid ros2 launch mass_perception mass_perception.launch.py \
  radar_enabled:=false camera_enabled:=false prefer_scan:=false \
  algorithm_level:=3 grid_width:=400.0 grid_height:=400.0 \
  grid_resolution:=2.0 fusion_update_rate:=2.0 > /tmp/perception.log 2>&1 &

# === 启动Python可视化 (修改后直接重启，无需编译) ===
DISPLAY=:1 setsid python3 ~/vrx_ws/src/mass_perception/scripts/mass_viz_chinese.py > /tmp/viz.log 2>&1 &

# === 运行独立Python节点 (新功能验证用) ===
source /opt/ros/humble/setup.bash && source ~/vrx_ws/install/setup.bash
python3 ~/vrx_ws/src/mass_perception/scripts/your_new_node.py
```

## ⚠️ 已踩过的坑 (必读!)
1. **Gazebo启动**: 需等15-20秒，否则ROS2话题不可用
2. **C++编译慢**: sensor_fusion_node.cpp编译~80秒，优先用Python验证
3. **可视化GIL阻塞**: 必须用matplotlib timer + rclpy.spin_once，不能用threading.Thread + rclpy.spin
4. **DISPLAY**: 可视化必须设置 `DISPLAY=:1`
5. **波浪过滤**: z ∈ [-0.5, 1.5]m 是水面，障碍物必须高于1.5m
6. **/wamv/pose**: 类型是 `tf2_msgs/TFMessage`，不是 `PoseStamped`
7. **栅格origin**: 自动计算 origin = -width/2，不要手动设置
8. **NumPy版本**: 必须用1.26.4，不要升级到2.x (和系统matplotlib不兼容)
9. **进程管理**: 用setsid启动后台进程，pkill -f xxx 清理
10. **colcon build**: 加 `--merge-install` 避免符号链接问题

请先从**任务1**开始: 创建带障碍物的自定义VRX世界文件，分散放置浮标、船只和平台。启动仿真后验证感知效果。可以先写个Python脚本快速检查LiDAR能否看到新障碍物。
