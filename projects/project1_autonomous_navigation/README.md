# Project 1: Autonomous Navigation Bot

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue?style=flat-square)
![SLAM](https://img.shields.io/badge/SLAM-slam_toolbox-green?style=flat-square)
![Nav2](https://img.shields.io/badge/Nav2-Navigation-orange?style=flat-square)
![Python](https://img.shields.io/badge/Python-3.10-blue?style=flat-square)

A differential drive robot that maps an unknown environment using SLAM, then autonomously navigates to any goal position using Nav2 — all running in Gazebo simulation.

## What It Does

1. Robot starts in an unknown room with no map
2. Builds a complete occupancy grid map using SLAM (slam_toolbox)
3. Saves the map to disk
4. Localizes itself on the saved map using AMCL
5. Navigates to any clicked goal point while avoiding obstacles

## Files

| File | Description |
|------|-------------|
| `dijkstra.py` | Dijkstra algorithm from scratch with matplotlib visualization |
| `astar.py` | A* algorithm with heuristic — from scratch |
| `pid_controller.py` | PID controller (P, I, D terms) applied to robot velocity |
| `pid_gazebo_direct.py` | PID applied directly to Gazebo robot joint control |

## Results

### Dijkstra vs A* — Same Grid, Same Path, Different Efficiency

![Dijkstra vs A*](astar_vs_dijkstra.png)

Dijkstra explores 65 cells. A* explores only 40 cells — 38% fewer — because the heuristic guides search toward the goal instead of exploring in all directions equally.

### Path Planning Output

![Dijkstra Result](dijkstra_result.png)

### PID Controller Comparison

![PID Comparison](pid_comparison.png)

## Algorithms

### A* Formula
f(n) = g(n) + h(n)
- g(n) = cost from start to current node
- h(n) = estimated cost to goal (Euclidean distance)

### PID Formula
output = Kp x error + Ki x integral(error) + Kd x d(error)/dt
- P term: proportional to current error
- I term: eliminates steady-state error
- D term: dampens oscillation

## Limitations

- Fake LIDAR used (synthetic scan data) — real sensor integration is next step
- Nav2 tuning done for simulation; real robot would need re-tuning

## Setup

```bash
python3 dijkstra.py
python3 astar.py
python3 pid_controller.py
```
