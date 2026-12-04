# ROS 2 Differential-Drive Robot: Simulation, SLAM & Autonomous Navigation

A differential-drive mobile robot built from scratch in **ROS 2 Humble** and **Gazebo Classic 11**. The robot maps an unknown room with LiDAR-based SLAM, localizes itself on the saved map, and autonomously patrols a set of waypoints using **Nav2**, driven by a custom **C++ action-client node**.

The project is designed simulation-first and hardware-ready: the same ROS 2 interfaces (`/cmd_vel`, `/odom`, `/scan`, TF) will later be bridged to a low-cost physical robot (ESP32 + micro-ROS).

---

## Features

- **Robot model in URDF/Xacro**: parametric chassis, two driven wheels, front caster, 360° LiDAR
- **Gazebo simulation**: custom 6 × 6 m room world with obstacles; diff-drive plugin for closed-loop velocity control and odometry
- **Complete TF2 tree**: `map → odom → base_footprint → base_link → {wheels, caster, lidar}`
- **SLAM mapping** with `slam_toolbox` (online async), including loop closure; map saved as `.pgm`/`.yaml`
- **Localization** with AMCL on the saved map
- **Autonomous navigation** with Nav2: global planning, local control, and costmaps with obstacle inflation
- **Dynamic obstacle avoidance**: the robot replans around obstacles inserted at runtime
- **Custom C++ patrol node** (`rclcpp_action`):
  - sends `NavigateToPose` goals through a configurable waypoint list in a loop
  - logs live feedback (distance remaining)
  - retries goals that Nav2 rejects during startup, and skips unreachable waypoints
  - publishes the initial pose automatically, so no manual RViz click is needed
  - waypoints, pause time and looping are set in YAML, with no recompiling needed

---

## System Architecture

```mermaid
flowchart LR
    subgraph Gazebo["Gazebo Classic 11"]
        DD["Diff-drive plugin"]
        LIDAR["LiDAR plugin"]
    end

    subgraph Nav2["Nav2"]
        MS["Map server"]
        AMCL["AMCL"]
        PL["Planner"]
        CT["Controller"]
        CM["Costmaps"]
    end

    PATROL["patrol_node (C++)"]

    LIDAR -- "/scan" --> AMCL
    LIDAR -- "/scan" --> CM
    DD -- "/odom + odom→base TF" --> AMCL
    MS -- "/map" --> AMCL
    MS -- "/map" --> CM
    PATROL -- "NavigateToPose goal" --> PL
    PL -- "path" --> CT
    CM --> PL
    CM --> CT
    CT -- "/cmd_vel" --> DD
    PL -. "feedback / result" .-> PATROL
```

During **mapping**, `slam_toolbox` replaces the map server and AMCL: it builds the map from `/scan` and publishes the `map → odom` transform.

---

## Repository Structure

```
.
├── my_robot_description/        # Robot model, world, maps and configs
│   ├── urdf/robot.urdf.xacro    # Robot: chassis, wheels, caster, LiDAR, Gazebo plugins
│   ├── worlds/room.world        # 6×6 m walled room with 3 obstacles
│   ├── launch/sim.launch.py     # Gazebo + robot_state_publisher + spawn
│   ├── config/
│   │   ├── slam_params.yaml     # slam_toolbox configuration
│   │   ├── nav2_params.yaml     # Nav2 configuration
│   │   └── mapping.rviz         # RViz layout for mapping
│   └── maps/
│       ├── my_map.pgm           # Saved occupancy grid
│       └── my_map.yaml
│
└── my_robot_navigation/         # Custom C++ navigation code
    ├── src/patrol_node.cpp      # Waypoint patrol using the Nav2 action interface
    ├── config/patrol_params.yaml
    └── launch/patrol.launch.py
```

---

## Robot Specifications (simulated)

| Parameter | Value |
|---|---|
| Drive type | Differential drive + front caster |
| Chassis (L × W × H) | 0.30 × 0.20 × 0.10 m |
| Wheel radius / separation | 0.05 m / 0.24 m |
| LiDAR | 360°, 360 samples, 0.12–12 m range, 10 Hz |
| Robot radius (Nav2) | 0.22 m |

---

## Prerequisites

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic 11

```bash
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-joint-state-publisher \
  ros-humble-teleop-twist-keyboard ros-humble-rviz2 ros-humble-tf2-tools \
  ros-humble-slam-toolbox ros-humble-nav2-map-server \
  ros-humble-navigation2 ros-humble-nav2-bringup
```

## Build

```bash
mkdir -p ~/robot_ws/src && cd ~/robot_ws/src
git clone https://github.com/dharabhadoria-hub/ros2-diff-drive-robot.git .
cd ~/robot_ws
colcon build --symlink-install
source install/setup.bash
```

---

## Usage

> Tip: Gazebo Classic sometimes leaves background processes running. Before each run:
> `killall -9 gzserver gzclient rviz2 2>/dev/null`

### 1. Simulation and teleoperation

```bash
ros2 launch my_robot_description sim.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard     # new terminal
```

### 2. Build a map with SLAM

```bash
# Terminal 1
ros2 launch my_robot_description sim.launch.py

# Terminal 2
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=$HOME/robot_ws/src/my_robot_description/config/slam_params.yaml \
  use_sim_time:=true

# Terminal 3
rviz2 -d $HOME/robot_ws/src/my_robot_description/config/mapping.rviz \
  --ros-args -p use_sim_time:=true

# Terminal 4: drive slowly around the room, then return to the start
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Save the map
cd ~/robot_ws/src/my_robot_description/maps
ros2 run nav2_map_server map_saver_cli -f my_map --ros-args -p use_sim_time:=true
```

### 3. Autonomous navigation (click a goal)

```bash
# Terminal 1
ros2 launch my_robot_description sim.launch.py

# Terminal 2
ros2 launch nav2_bringup bringup_launch.py \
  map:=$HOME/robot_ws/src/my_robot_description/maps/my_map.yaml \
  params_file:=$HOME/robot_ws/src/my_robot_description/config/nav2_params.yaml \
  use_sim_time:=True

# Terminal 3
rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz \
  --ros-args -p use_sim_time:=true
```

In RViz, set **2D Pose Estimate** at the robot's position, then send a **Nav2 Goal**.

### 4. Autonomous patrol (custom C++ node)

Start terminals 1–3 from step 3 (with a fresh Gazebo, so the robot is at its spawn point), then:

```bash
ros2 launch my_robot_navigation patrol.launch.py
```

Example output:

```
[patrol_node]: Loaded 6 waypoints (loop=true)
[patrol_node]: Nav2 is ready.
[patrol_node]: Published initial pose (0, 0, 0)
[patrol_node]: -> Waypoint 1/6: (2.20, 0.00, yaw 1.57)
[patrol_node]: Goal rejected (Nav2 still activating?), retrying in 2 s [1/10]
[patrol_node]: -> Waypoint 1/6: (2.20, 0.00, yaw 1.57)
[patrol_node]:    1.85 m remaining
[patrol_node]:    Reached waypoint 1
...
[patrol_node]: ===== Starting lap 2 =====
```

#### Patrol configuration (`my_robot_navigation/config/patrol_params.yaml`)

| Parameter | Type | Description |
|---|---|---|
| `waypoints` | double[] | Flat list of `x, y, yaw` triples in the `map` frame |
| `loop` | bool | Repeat the route forever, or stop after one pass |
| `pause_at_waypoint` | double | Seconds to wait at each waypoint |
| `set_initial_pose` | bool | Publish `(0, 0, 0)` to `/initialpose` at startup. Use only when the robot is at its spawn point |

Always write waypoint values as decimals (`0.0`, not `0`). ROS 2 rejects arrays that mix integers and doubles.

---

## Key Topics and Frames

| Topic | Type | Source |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 controller / teleop |
| `/odom` | `nav_msgs/Odometry` | Gazebo diff-drive plugin |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo LiDAR plugin |
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox / map server |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 BT navigator |

```
map ──(AMCL / slam_toolbox)──► odom ──(diff-drive plugin)──► base_footprint
    └─► base_link ─┬─► left_wheel
                   ├─► right_wheel
                   ├─► caster_wheel
                   └─► lidar_link
```

---

## Lessons Learned

- **"Frame [map] does not exist"** in RViz was caused by leftover `gzserver` processes and nodes running on wall-clock time while Gazebo used sim time. The fix: stop stale processes and run every node with `use_sim_time:=true`.
- **Map quality matters for Nav2.** Driving slowly, following the walls, circling each obstacle and returning to the start (loop closure) removes unexplored "shadows" that confuse the planner.
- **Nav2 accepts goals only after full activation.** Its action server exists before the costmaps are active, which happens only after the initial pose is set. The patrol node therefore retries rejected goals instead of skipping them.

---

## Roadmap

- [x] **Phase 1**: Robot model (URDF/Xacro), Gazebo simulation, TF tree, teleoperation
- [x] **Phase 2**: LiDAR + SLAM mapping with slam_toolbox
- [x] **Phase 3**: Nav2 localization and navigation + custom C++ patrol node
- [ ] **Phase 4**: Perception: depth camera, 3D obstacle detection in costmaps, OpenCV node in C++
- [ ] **Phase 5**: Real hardware: ESP32 + micro-ROS + `ros2_control` with motor encoders
- [ ] **Phase 6**: Web dashboard (Foxglove / rosbridge) for monitoring and goal sending
- [ ] **Phase 7**: Stretch goals: multi-robot simulation, RL-based navigation, object detection

---

## Author

**Dhara Bhadoria** · [GitHub @dharabhadoria-hub](https://github.com/dharabhadoria-hub)

Licensed under the MIT License (see `package.xml`).
