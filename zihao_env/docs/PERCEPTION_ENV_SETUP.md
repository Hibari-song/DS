# 感知环境搭建（对齐科研计划书）

目标：构建可运行的多源协同感知环境，覆盖
1) 多源感知融合与不确定性建模
2) 动态目标辨识与波浪干扰抑制
3) 通信受限下关键数据压缩
4) 深度学习感知模块（可插拔）
5) 真实视频测试预留接口

---

## 1. 依赖与基础环境

```bash
# ROS2 + VRX 环境已安装的情况下
source /opt/ros/humble/setup.bash
source ~/vrx_ws/install/setup.bash
```

可选依赖（深度学习/视频输入）：
- `opencv-python`
- `onnxruntime`（若使用 ONNX 模型）
- `cv_bridge`（ROS 图像转换）

---

## 2. 仿真环境启动（VRX）

```bash
cd ~/vrx_ws && source install/setup.bash
ros2 launch vrx_gz competition.launch.py world:=sydney_regatta
```

---

## 3. MASS 多源协同感知系统

```bash
cd ~/vrx_ws && source install/setup.bash
ros2 launch mass_perception mass_perception.launch.py \
  weather_condition:=0 \
  sea_state:=2 \
  bandwidth_limit:=10000 \
  algorithm_level:=3 \
  compression_level:=3
```

核心输出话题：
- `/mass/risk_grid_map` : 风险栅格地图
- `/mass/confirmed_targets` : 目标辨识结果
- `/mass/compressed_data` : 压缩数据包

---

## 4. 深度学习感知（可插拔模块）

### 4.1 启动深度学习节点（仿真相机输入）

```bash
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

### 4.2 模型替换

将模型权重放入：
```
~/vrx_ws/zihao_env/models/
```
并在 `mass_dl_config.yaml` 中配置：
```
model.backend: onnx
model.path: ~/vrx_ws/zihao_env/models/ship_detector.onnx
```

---

## 5. 真实视频测试（预留接口）

### 5.1 将真实视频发布为 ROS 图像话题

```bash
python3 ~/vrx_ws/zihao_env/scripts/video_input_publisher.py \
  --video /path/to/real_video.mp4 \
  --topic /mass/real_video/image_raw --fps 15 --loop
```

### 5.2 切换深度学习节点输入

在 `mass_dl_config.yaml` 中修改：
```
topics.input_image: /mass/real_video/image_raw
```

然后重启深度学习节点。

---

## 6. 对齐科研计划书的功能映射

- 多源感知融合：`mass_perception` 内 `sensor_fusion_node`
- 不确定性建模：`evidence_theory` + `risk_grid_map`
- 动态目标辨识：`target_identification_node`
- 通信受限压缩：`data_compression_node`
- 深度学习感知：`mass_dl_perception_node.py`（可替换模型）
- 真实视频测试：`video_input_publisher.py`（预留接口）

---

## 7. 常用检查

```bash
# 节点检查
ros2 node list | grep mass

# 话题检查
ros2 topic list | grep mass

# 订阅检测结果
ros2 topic echo /mass/dl/detections --once
```
