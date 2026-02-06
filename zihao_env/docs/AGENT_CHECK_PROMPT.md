# VRX 多传感器融合验证平台 - Agent 检查提示词

## 🤖 Agent Prompt for Project Verification

请复制以下提示词给AI Agent使用：

---

```
你是一个专业的ROS2/Gazebo项目检查员。请全面检查位于 ~/vrx_ws/zihao_env/ 的VRX多传感器融合验证平台项目。

## 检查任务

### 1. 项目结构检查
- [ ] 检查 ~/vrx_ws/zihao_env/ 目录结构是否完整
- [ ] 确认 scripts/ 目录下所有核心脚本存在
- [ ] 确认 configs/ 目录下配置文件存在
- [ ] 检查 README.md 是否存在且内容完整

执行命令：
```bash
ls -la ~/vrx_ws/zihao_env/
ls -la ~/vrx_ws/zihao_env/scripts/
ls -la ~/vrx_ws/zihao_env/configs/
```

### 2. 核心脚本完整性检查

检查以下PDCA模块脚本是否存在且可执行：
- [ ] spawn_targets.py (A: 目标生成)
- [ ] gt_publisher.py (B: 真值发布)
- [ ] sensor_degradation.py (C: 传感器退化)
- [ ] data_logger.py (D: 数据记录)
- [ ] risk_grid.py (E: 风险网格)
- [ ] target_tracker.py (F: 目标跟踪)
- [ ] analyze_episode.py (G: 分析评估)

检查控制面板：
- [ ] vrx_simple_panel.py (主控制面板)
- [ ] tracking_visualizer.py (可视化)

执行命令：
```bash
for f in spawn_targets gt_publisher sensor_degradation data_logger risk_grid target_tracker analyze_episode vrx_simple_panel tracking_visualizer; do
  [ -f ~/vrx_ws/zihao_env/scripts/${f}.py ] && echo "✓ ${f}.py 存在" || echo "✗ ${f}.py 缺失"
done
```

### 3. Python语法检查

对每个核心脚本进行语法验证：
```bash
cd ~/vrx_ws/zihao_env/scripts
python3 -m py_compile spawn_targets.py && echo "✓ spawn_targets.py 语法正确"
python3 -m py_compile gt_publisher.py && echo "✓ gt_publisher.py 语法正确"
python3 -m py_compile target_tracker.py && echo "✓ target_tracker.py 语法正确"
python3 -m py_compile vrx_simple_panel.py && echo "✓ vrx_simple_panel.py 语法正确"
```

### 4. ROS2环境检查

确认ROS2环境配置正确：
```bash
source /opt/ros/humble/setup.bash
source ~/vrx_ws/install/setup.bash
ros2 --version
```

### 5. VRX包检查

确认VRX包已正确安装：
```bash
ros2 pkg list | grep vrx
ls ~/vrx_ws/src/vrx/
```

### 6. 功能测试

#### 6.1 启动VRX仿真（终端1）
```bash
cd ~/vrx_ws && source install/setup.bash
ros2 launch vrx_gz competition.launch.py world:=sydney_regatta
```

等待30秒后检查Gazebo是否显示海面和WAM-V船。

#### 6.2 检查传感器话题
```bash
source ~/vrx_ws/install/setup.bash
ros2 topic list | grep wamv
```

应该看到：
- /wamv/sensors/gps/gps/fix
- /wamv/sensors/imu/imu/data
- /wamv/sensors/lidars/lidar_wamv_sensor/scan
- /wamv/thrusters/left/thrust
- /wamv/thrusters/right/thrust

#### 6.3 测试目标生成
```bash
cd ~/vrx_ws && source install/setup.bash
python3 ~/vrx_ws/zihao_env/scripts/spawn_targets.py --num 3 --seed 123
```

检查是否输出目标生成信息。

#### 6.4 测试真值发布
```bash
cd ~/vrx_ws && source install/setup.bash
python3 ~/vrx_ws/zihao_env/scripts/gt_publisher.py &
sleep 3
ros2 topic echo /gt/targets --once
```

检查是否有JSON格式的目标数据。

#### 6.5 测试目标跟踪
```bash
cd ~/vrx_ws && source install/setup.bash
python3 ~/vrx_ws/zihao_env/scripts/target_tracker.py &
sleep 5
ros2 topic echo /tracker/targets --once
```

检查是否输出跟踪结果，包含 num_tracks 和 tracks 字段。

#### 6.6 测试控制面板
```bash
cd ~/vrx_ws && source install/setup.bash
python3 ~/vrx_ws/zihao_env/scripts/vrx_simple_panel.py &
```

检查GUI窗口是否正常显示。

#### 6.7 测试船只控制
```bash
source ~/vrx_ws/install/setup.bash
ros2 topic pub --once /wamv/thrusters/left/thrust std_msgs/msg/Float64 '{data: 300}'
ros2 topic pub --once /wamv/thrusters/right/thrust std_msgs/msg/Float64 '{data: 300}'
```

在Gazebo中确认船只开始移动。

### 7. 配置文件检查

检查配置文件内容：
```bash
cat ~/vrx_ws/zihao_env/configs/sensor_degradation.yaml
cat ~/vrx_ws/zihao_env/configs/scenarios/harbor.yaml
```

### 8. 清理测试进程

测试完成后清理：
```bash
pkill -f "spawn_targets\|gt_publisher\|target_tracker\|vrx_simple_panel"
pkill -f "gz sim"
```

---

## 输出报告格式

请按以下格式输出检查报告：

```
# VRX项目检查报告

## 1. 项目结构
- 主目录: ✓/✗
- scripts目录: ✓/✗ (X个文件)
- configs目录: ✓/✗ (X个文件)
- README.md: ✓/✗

## 2. 核心脚本
- spawn_targets.py: ✓/✗
- gt_publisher.py: ✓/✗
- target_tracker.py: ✓/✗
- vrx_simple_panel.py: ✓/✗
- [其他脚本...]

## 3. 语法检查
- 通过: X/Y 个脚本
- 失败: [列出失败的脚本]

## 4. ROS2环境
- ROS2版本: humble/其他
- VRX包: ✓/✗

## 5. 功能测试
- VRX仿真启动: ✓/✗
- 传感器话题: ✓/✗
- 目标生成: ✓/✗
- 真值发布: ✓/✗
- 目标跟踪: ✓/✗
- 控制面板: ✓/✗
- 船只控制: ✓/✗

## 6. 发现的问题
1. [问题描述]
2. [问题描述]

## 7. 建议修复
1. [修复建议]
2. [修复建议]

## 总结
项目完整性: X%
功能可用性: X%
```
```

---

## 🔧 快速检查命令（一键执行）

```bash
#!/bin/bash
echo "=== VRX 项目快速检查 ==="

echo -e "\n[1] 检查目录结构..."
[ -d ~/vrx_ws/zihao_env ] && echo "✓ 主目录存在" || echo "✗ 主目录缺失"
[ -d ~/vrx_ws/zihao_env/scripts ] && echo "✓ scripts目录存在" || echo "✗ scripts目录缺失"
[ -d ~/vrx_ws/zihao_env/configs ] && echo "✓ configs目录存在" || echo "✗ configs目录缺失"

echo -e "\n[2] 检查核心脚本..."
for f in spawn_targets gt_publisher target_tracker vrx_simple_panel; do
  [ -f ~/vrx_ws/zihao_env/scripts/${f}.py ] && echo "✓ ${f}.py" || echo "✗ ${f}.py 缺失"
done

echo -e "\n[3] 检查语法..."
cd ~/vrx_ws/zihao_env/scripts
for f in spawn_targets gt_publisher target_tracker; do
  python3 -m py_compile ${f}.py 2>/dev/null && echo "✓ ${f}.py 语法正确" || echo "✗ ${f}.py 语法错误"
done

echo -e "\n[4] 检查ROS2..."
source /opt/ros/humble/setup.bash 2>/dev/null && echo "✓ ROS2 Humble" || echo "✗ ROS2未找到"
source ~/vrx_ws/install/setup.bash 2>/dev/null && echo "✓ VRX workspace" || echo "✗ VRX workspace未编译"

echo -e "\n=== 检查完成 ==="
```

保存为 `~/vrx_ws/zihao_env/scripts/check_project.sh` 并执行：
```bash
chmod +x ~/vrx_ws/zihao_env/scripts/check_project.sh
~/vrx_ws/zihao_env/scripts/check_project.sh
```
