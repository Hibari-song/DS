# VRX 海洋仿真环境 - 顶刊参考与复现指南

## 📚 顶刊常用海洋仿真框架

### 1. VRX (Virtual RobotX) ⭐ 推荐
- **论文**: Bingham et al., "Toward Maritime Robotic Simulation in Gazebo", MTS/IEEE OCEANS 2019
- **GitHub**: https://github.com/osrf/vrx (500+ stars)
- **特点**: 无人水面艇 (USV) 仿真，波浪、风力、传感器
- **适用**: 水面导航、目标检测、多船协作

```bibtex
@InProceedings{bingham19toward,
  Title     = {Toward Maritime Robotic Simulation in Gazebo},
  Author    = {Brian Bingham and Carlos Aguero and Michael McCarrin and Joseph Klamo and Joshua Malia and Kevin Allen and Tyler Lum and Marshall Rawson and Rumman Waqar},
  Booktitle = {Proceedings of MTS/IEEE OCEANS Conference},
  Year      = {2019},
  Address   = {Seattle, WA},
  Month     = {October}
}
```

### 2. UUV Simulator / Plankton
- **论文**: Manhães et al., "UUV Simulator: A Gazebo-based package for underwater intervention and multi-robot simulation", OCEANS 2016
- **GitHub**: https://github.com/uuvsimulator/uuv_simulator (700+ stars)
- **ROS2版**: https://github.com/Liquid-ai/Plankton
- **特点**: 水下机器人 (AUV/ROV) 水动力学仿真
- **适用**: 水下导航、操作臂控制、声纳仿真

```bibtex
@inproceedings{Manhaes_2016,
  title     = {UUV Simulator: A Gazebo-based package for underwater intervention and multi-robot simulation},
  author    = {Musa Morena Marcusso Manhães and Sebastian A. Scherer and Martin Voss and Luiz Ricardo Douat and Thomas Rauschenbach},
  booktitle = {OCEANS 2016 MTS/IEEE Monterey},
  year      = {2016},
  doi       = {10.1109/oceans.2016.7761080}
}
```

### 3. DAVE (Deep-sea Autonomous Vehicle Environment)
- **来源**: Field Robotics Lab (NPS/WHOI)
- **GitHub**: https://github.com/Field-Robotics-Lab/dave (276 stars)
- **论文**: OCEANS 2021
- **特点**: 深海环境、声纳、DVL、USBL、水下相机
- **适用**: 深海探测、水下定位、水下操作

### 4. MBZIRC Maritime Grand Challenge
- **来源**: Open Source Robotics Foundation
- **GitHub**: https://github.com/osrf/mbzirc (88 stars)
- **特点**: 海上多机器人协作任务
- **适用**: 无人艇-无人机协同、目标搜索

---

## 🔬 顶会/顶刊发表案例

### ICRA / IROS (机器人顶会)
1. **多传感器融合定位**
   - 使用 VRX + GPS/IMU/LiDAR 融合
   - 引用: VRX 2019 论文

2. **水面目标检测**
   - 使用 VRX 相机 + YOLO
   - 环境: 波浪、雾、光照变化

3. **路径规划与避障**
   - 使用 VRX + 激光雷达
   - 引用: UUV Simulator 论文

### JFR (Journal of Field Robotics)
- 真实数据 + 仿真数据对比验证
- 推荐同时使用 VRX 仿真 + 实船数据

### Ocean Engineering
- 水动力学仿真验证
- 使用 UUV Simulator 的水动力学插件

---

## 🛠️ 环境配置

### 当前配置 (Gazebo Garden 7)
```bash
# 启动仿真
cd ~/vrx_ws && ./zihao_env/run_env.sh

# 启动控制面板
python3 ~/vrx_ws/zihao_env/vrx_control_panel.py
```

### 升级到 Harmonic (8)
```bash
# 运行升级脚本
chmod +x ~/vrx_ws/zihao_env/upgrade_to_harmonic.sh
~/vrx_ws/zihao_env/upgrade_to_harmonic.sh
```

---

## 📊 传感器配置对照表

| 传感器 | VRX话题 | 顶刊常用 |
|--------|---------|----------|
| 前视相机 | /wamv/sensors/cameras/front_*/image_raw | ✅ SLAM, 目标检测 |
| GPS | /wamv/sensors/gps/gps/fix | ✅ 全局定位 |
| IMU | /wamv/sensors/imu/imu/data | ✅ 姿态估计 |
| LiDAR | /wamv/sensors/lidars/*/scan | ✅ 避障、建图 |
| 声纳 | DAVE 提供 | 水下探测 |
| DVL | DAVE 提供 | 水下速度测量 |

---

## 📝 论文写作建议

### 仿真环境描述模板
```
We validate our algorithm using the Virtual RobotX (VRX) simulation 
environment [1], which provides realistic wave dynamics, wind effects, 
and multi-sensor configurations for unmanned surface vehicles. The 
simulation runs on Gazebo Sim with ROS 2 Humble integration.

[1] B. Bingham et al., "Toward Maritime Robotic Simulation in Gazebo," 
    in Proc. MTS/IEEE OCEANS, Seattle, WA, USA, Oct. 2019.
```

### 实验设置描述
```
The experimental setup includes:
- Platform: WAM-V USV model with differential thrust configuration
- Sensors: 4 cameras (1280×720, 30Hz), 16-beam LiDAR (10Hz), 
           GPS (10Hz), IMU (100Hz)
- Environment: Sydney Regatta course with wave gain 0.8-1.5, 
               wind speed 5-15 m/s, visibility 20-100m (fog)
```

---

## 🔗 有用链接

- VRX Wiki: https://github.com/osrf/vrx/wiki
- Gazebo Harmonic: https://gazebosim.org/docs/harmonic
- ROS 2 Humble: https://docs.ros.org/en/humble/
- DAVE 文档: https://field-robotics-lab.github.io/dave.doc/
