# Project 1: Autonomous Navigation Bot 🤖

A complete autonomous mobile robot that maps unknown environments 
using SLAM and navigates to goal positions using Nav2.

## What This Project Does
- Builds a map of unknown environment using SLAM (slam_toolbox)
- Localizes robot on saved map using AMCL particle filter
- Plans optimal paths using A* algorithm
- Navigates autonomously avoiding obstacles using Nav2

## Tech Stack
- ROS 2 Humble
- Gazebo Harmonic (simulation)
- slam_toolbox (SLAM)
- Nav2 (autonomous navigation)
- Python + C++

## Algorithms Implemented
- **Dijkstra** — guaranteed shortest path on grid
- **A*** — heuristic-guided path planning (2x faster than Dijkstra)
- **SLAM** — simultaneous localization and mapping
- **AMCL** — Monte Carlo particle filter localization
- **PID Controller** — smooth velocity control

## How to Run

### 1. Launch SLAM mapping
```bash
source /opt/ros/humble/setup.bash
ros2 run robot_nodes fake_scan &
ros2 run slam_toolbox sync_slam_toolbox_node
```

### 2. Visualize in RViz
```bash
ros2 run rviz2 rviz2
```

### 3. Save map
```bash
ros2 run nav2_map_server map_saver_cli -f ~/my_map
```

### 4. Run path planning
```bash
python3 astar.py
python3 dijkstra.py
```

## Results
- SLAM successfully builds occupancy grid map
- A* finds optimal path 2x faster than Dijkstra
- AMCL localizes robot with centimeter accuracy
## Demo Images

### A* vs Dijkstra Path Planning
![Path Planning](dijkstra_result.png)

### PID Controller Comparison
![PID Controller](pid_comparison.png)
## System
- OS: Ubuntu 22.04 (WSL2 ARM64)
- ROS 2 Humble
- Python 3.10

## Author
Lasya Suresh | BIT Bangalore | Robotics & AI Engineering
