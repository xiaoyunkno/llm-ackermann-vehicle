# Ackermann 机器人仿真与导航控制系统

基于 ROS 2 Humble 的阿克曼转向机器人仿真项目，集成 Gazebo 物理仿真、Nav2 导航栈和 LLM 自然语言控制。

## 功能特性

- 🤖 四轮阿克曼转向机器人模型
- 🌍 Gazebo 物理仿真环境（10m × 10m 场地）
- 🧭 Nav2 自主导航与路径规划
- 🤖 LLM 驱动的自然语言控制（支持中文指令）
- 📷 实时视觉反馈（相机）
- 🎮 支持终端输入和话题指令

## 系统要求

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Ignition/Gazebo
- Python 3.10+

## 安装与构建

### 1. 安装依赖

```bash
sudo apt update
sudo apt install -y \
    ros-humble-desktop \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-nav2-bringup \
    ros-humble-ros-gz-bridge \
    ros-humble-gz-ros2-control \
    ros-humble-xacro
```

### 2. 创建工作空间（如果还没有）

```bash
cd /home/***/ackermann_ws
```

### 3. 构建项目

```bash
colcon build --symlink-install
source install/setup.bash
```

建议将 `source /home/inory/ackermann_ws/install/setup.bash` 添加到 `~/.bashrc` 文件末尾：

```bash
echo "source /home/inory/ackermann_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 使用指南

#### 步骤 1：启动仿真

```bash
ros2 launch ackermann_v2 vehicle.launch.py
```

#### 步骤 2：启动导航

```bash
ros2 launch ackermann_v2 navigation.launch.py
```
#### 步骤 3：设置初始位姿

** 通过 RViz 设置**

1. 在 RViz 窗口中，点击顶部工具栏的 **"2D Pose Estimate"** 按钮
2. 在地图上点击机器人的大致位置
3. 拖动鼠标设置朝向角度
4. 松开鼠标完成设置

#### 步骤 4：启动 llm 控制器

```bash
ros2 run ackermann_v2 embodied_ai_controller.py
```

你会看到提示：
```
******** 请在终端输入指令或通过 /user_command 话题发送指令 ********
```

#### 步骤 4：发送自然语言指令

**方法 A：终端直接输入**

在运行 AI 控制器的终端中输入指令并回车：

```
前进1米
右转90度
去坐标点(2, 3)
画一个半径为1米的圆
回到起点
向右前进1米
```

**方法 B：通过话题发送**

```bash
# 发送中文指令
ros2 topic pub /user_command std_msgs/msg/String "data: '前进1米'" --once

# 发送导航指令
ros2 topic pub /user_command std_msgs/msg/String "data: '去坐标点(3, -2)'" --once

# 发送组合指令
ros2 topic pub /user_command std_msgs/msg/String "data: '先往前走1米，然后右转，再前进2米'" --once
```

#### 支持的指令类型

**运动控制指令**（直接速度控制）：
- `前进1米` / `后退2米`
- `左转90度` / `右转45度`
- `画一个半径为1米的圆`
- `走8字形`

**导航指令**（Nav2 路径规划）：
- `去坐标点(2, 3)` / `导航到(-1, 2)`
- `回到起点` / `去场地中心`
- `向右前方走一段距离`

**组合指令**：
- `向右转后前进1米`（先转90°，再前进1米）
- `前进1米再左转`（先前进，再左转90°）
- `先往前走1米，然后往右走1米，最后回到起点`


