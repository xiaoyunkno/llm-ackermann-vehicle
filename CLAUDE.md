# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a ROS 2 (Humble) workspace for an **Ackermann steering vehicle** with **embodied AI control** capabilities. The system integrates:
- Gazebo simulation environment (Ignition/Gazebo)
- Nav2 navigation stack for autonomous path planning
- LLM-based natural language command processing
- Hybrid control system combining direct velocity control and goal navigation

The robot is a four-wheeled vehicle with Ackermann steering kinematics, simulated in a 10m × 10m arena with obstacles.

## Build and Run Commands

### Building the workspace
```bash
cd /home/inory/ackermann_ws
colcon build --symlink-install
source install/setup.bash
```

### Launching the simulation
```bash
# Launch vehicle in Gazebo simulation
ros2 launch ackermann_v2 vehicle.launch.py

# Optional: specify initial position (default: 0, 0, 0.1)
ros2 launch ackermann_v2 vehicle.launch.py x:=1.0 y:=-2.0 z:=0.1 Y:=0.78
```

### Launching navigation stack
```bash
# Launch Nav2 with RViz
ros2 launch ackermann_v2 navigation.launch.py

# Optional: specify map file or initial pose
ros2 launch ackermann_v2 navigation.launch.py map:=/path/to/map.yaml
```

### Running the AI controller
```bash
# Run the embodied AI controller (supports terminal input and /user_command topic)
ros2 run ackermann_v2 embodied_ai_controller.py
```

### Common development tasks
```bash
# Check available topics
ros2 topic list

# View odometry
ros2 topic echo /odom

# Send manual velocity command
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.0}}"

# Send user command to AI controller
ros2 topic pub /user_command std_msgs/msg/String "data: '前进1米'"

# Check robot state
ros2 topic echo /robot_state

# Check Nav2 status
ros2 action list
```

## Architecture

### High-Level System Design

The system uses a **hybrid control architecture** that selects between two control modes based on task type:

1. **Motion Control Mode (ID=1)**: Direct velocity control via `/cmd_vel`
   - Used for: primitive movements (forward/backward, turning), trajectory execution
   - Bypasses Nav2, directly controls wheel velocities
   - Must obey Ackermann steering constraints

2. **Navigation Mode (ID=2)**: Goal-oriented navigation via Nav2
   - Used for: reaching specific coordinates, point-to-point navigation with obstacle avoidance
   - Nav2 handles path planning and collision avoidance
   - Only requires target (x, y) coordinates

### Key Components

**1. Robot Model** (`model/vehicle.xacro`)
- Xacro-based URDF robot description
- Four-wheeled vehicle with Ackermann steering (front wheels steer, rear wheels drive)
- Parameters loaded from `config/parameters.yaml`:
  - Body: 0.3m × 0.18m × 0.05m, steel (7850 kg/m³)
  - Wheels: radius 0.04m, rubber (900 kg/m³)
  - Max steering angle: 0.61 rad (~35°)
  - Max velocity: 2.0 m/s

**2. Launch Files**
- `vehicle.launch.py`: Spawns robot in Gazebo with world environment
  - Loads robot description and parameters
  - Starts Gazebo simulator with custom world
  - Configures ROS-Gazebo bridges (camera, odometry, lidar)
  - Spawns robot at specified pose

- `navigation.launch.py`: Launches Nav2 navigation stack
  - Loads map and Nav2 parameters
  - Starts Nav2 bringup (controller, planner, behavior server)
  - Launches RViz with navigation config

**3. AI Controller** (`scripts/embodied_ai_controller.py`)
Core control node implementing the embodied AI system:

- **Subscriptions**:
  - `/odom` (nav_msgs/Odometry): Robot pose and velocity feedback
  - `/user_command` (std_msgs/String): Natural language commands

- **Publications**:
  - `/cmd_vel` (geometry_msgs/Twist): Velocity commands for motion control
  - `/initialpose` (geometry_msgs/PoseWithCovarianceStamped): Initial pose estimation

- **Action Clients**:
  - `/navigate_to_pose` (nav2_msgs/NavigateToPose): Nav2 goal navigation

- **Control Flow**:
  1. Receive user command (via terminal or `/user_command`)
  2. Get current robot pose from odometry
  3. Call LLM API (Qwen2.5-VL-72B-Instruct via SiliconFlow)
  4. Parse JSON response into action sequence
  5. Execute actions:
     - ID=1: Publish to `/cmd_vel` for specified duration
     - ID=2: Send goal to Nav2 and wait for completion

**4. Prompt Engineering** (`PROMPT_ENGINEERING.md`)
- Comprehensive system prompt for LLM (written in Chinese)
- Defines task classification logic (motion control vs navigation)
- Specifies Ackermann kinematics constraints
- Provides few-shot examples for various command types
- Critical rule: "turn then move" composite actions should be decomposed into separate steps

**5. Configuration Files**
- `config/parameters.yaml`: Robot physical parameters (body, wheels, camera)
- `config/ros_gz_bridge.yaml`: Gazebo-ROS topic bridges
- `config/nav2_params.yaml`: Nav2 navigation parameters
- `maps/my_map.yaml` + `.pgm`: Occupancy grid map for navigation

**6. Simulation Environment** (`zk_project/`)
- Custom Gazebo world (`project.world`)
- 3D models: walls, obstacles (refrigerator, trash bin)
- 10m × 10m arena with coordinates in range [-5.0, 5.0]

### Coordinate Systems

- **Odometry frame** (`odom`): Robot's dead-reckoned position
- **Map frame** (`map`): Global coordinate system for navigation
- **Base link** (`base_link`): Robot body center
- Origin (0, 0, 0): Center of the arena
- X-axis: Forward direction (north)
- Y-axis: Left direction (west)
- Yaw angle θ=0: Facing +X direction

### Ackermann Steering Constraints

The robot **cannot**:
- Move laterally (no strafing, `linear_y` always 0)
- Rotate in place (cannot turn when `linear_x = 0`)
- Make sharp turns (minimum turning radius depends on velocity)

The robot **must**:
- Maintain forward motion while turning (`linear_x > 0` when `angular_z ≠ 0`)
- Respect steering angle limits (±0.61 rad)

Kinematic equation: `θ̇ = (v / L) * tan(δ) ≈ ω`

Where:
- `v` = linear velocity (m/s)
- `ω` = angular velocity (rad/s)
- `L` = wheelbase
- `δ` = steering angle

### LLM Integration

The system uses **Qwen2.5-VL-72B-Instruct** model via SiliconFlow API:
- Model: `Qwen/Qwen2.5-VL-72B-Instruct`
- API endpoint: `https://api.siliconflow.cn/v1/chat/completions`
- System prompt loaded from `PROMPT_ENGINEERING.md`
- Input: Current pose (x, y, θ) + user command
- Output: JSON array of actions with two types:
  - Motion control (ID=1): `{params: {linear_x, angular_z}, duration}`
  - Navigation (ID=2): `{params: {x, y}}`

## Key Design Decisions

1. **Task Classification**: The LLM distinguishes between motion primitives and navigation goals to use appropriate control methods
2. **Pose Tracking**: Uses odometry only (no SLAM), assuming perfect localization in simulation
3. **Composite Actions**: Commands like "right turn then forward 1m" are decomposed into sequential actions (turn 90°, then move 1m)
4. **Safety Limits**: Velocity and position hard-coded to prevent arena boundary violations
5. **Threading**: Command execution runs in separate thread to avoid blocking ROS callback

## File Structure

```
src/ackermann_v2/
├── CMakeLists.txt              # Build configuration
├── package.xml                 # ROS 2 package manifest
├── PROMPT_ENGINEERING.md       # LLM system prompt (Chinese)
├── config/
│   ├── parameters.yaml         # Robot physical parameters
│   ├── ros_gz_bridge.yaml      # Gazebo-ROS topic bridges
│   └── nav2_params.yaml        # Nav2 navigation parameters
├── launch/
│   ├── vehicle.launch.py       # Gazebo simulation launch
│   └── navigation.launch.py    # Nav2 navigation launch
├── model/
│   └── vehicle.xacro           # Robot URDF model
├── scripts/
│   └── embodied_ai_controller.py  # Main AI control node
├── maps/
│   ├── my_map.yaml             # Map metadata
│   └── my_map.pgm              # Occupancy grid image
├── rviz/
│   └── nav2.rviz               # RViz configuration
└── zk_project/
    ├── project.world           # Gazebo world file
    └── models/                 # 3D model assets
```

## Development Notes

- The robot starts at origin (0, 0, 0) by default
- Always launch `vehicle.launch.py` before `navigation.launch.py`
- The AI controller requires an active internet connection for LLM API calls
- Chinese language commands are supported by the LLM prompt
- Execution lock prevents concurrent command processing
- Timeout for Nav2 goals: 60 seconds
- Control frequency for velocity commands: 50 Hz

## Troubleshooting

- **Robot doesn't move**: Check if Gazebo is running and `/cmd_vel` topic is connected
- **Nav2 goals fail**: Verify map is loaded and Nav2 servers are active (`ros2 action list`)
- **LLM API errors**: Check API key in controller node parameters
- **Localization drift**: The system uses odometry only; perfect localization is assumed in simulation
- **Strange trajectories**: Verify Ackermann constraints are respected (no in-place rotation)
