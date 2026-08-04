# 🤖 14-Day Robotics Sprint

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue?style=flat-square&logo=ros)
![Python](https://img.shields.io/badge/Python-3.10-blue?style=flat-square&logo=python)
![C++](https://img.shields.io/badge/C++-17-blue?style=flat-square&logo=cplusplus)
![OpenCV](https://img.shields.io/badge/OpenCV-4.x-green?style=flat-square&logo=opencv)
![PyBullet](https://img.shields.io/badge/PyBullet-Simulation-orange?style=flat-square)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange?style=flat-square)
![Platform](https://img.shields.io/badge/Platform-ARM64%20Snapdragon%20X-red?style=flat-square)

**9 core robotics topics. 3 complete projects. Built in 5 days on Snapdragon X ARM64.**

All code written from scratch — no templates, no tutorials copy-pasted. Every algorithm implemented, understood, and documented.

---

## 📂 Projects

### 🗺️ [Project 1: Autonomous Navigation Bot](projects/project1_autonomous_navigation/)
> SLAM mapping + Nav2 autonomous navigation + A\* and Dijkstra path planning in Gazebo Harmonic

A differential drive robot that builds a complete map of an unknown environment using SLAM, then autonomously navigates to any goal position while avoiding obstacles.

**Skills:** ROS 2 | Gazebo Harmonic | slam_toolbox | Nav2 | A\* | Dijkstra | PID Control

![Dijkstra vs A*](projects/project1_autonomous_navigation/astar_vs_dijkstra.png)

---

### 🦾 [Project 2: 6-DOF Arm with Visual Grasping](projects/project2_arm_visual_grasping/)
> Forward + Inverse Kinematics + PyBullet simulation + OpenCV object detection

A 6 degree-of-freedom robot arm that computes IK solutions analytically to reach target poses. Integrated with OpenCV HSV detection — arm autonomously reaches for detected objects.

**Skills:** Kinematics (FK + IK) | DH Parameters | PyBullet | OpenCV | YOLOv8 | Python

![Arm Reaching](projects/project2_arm_visual_grasping/arm_reaching_final.png)

---

### 🧠 [Project 3: Embodied AI Agent](projects/project3_embodied_ai_agent/)
> Natural language → robot joint commands (RT-2 architecture)

An LLM-style robot agent that parses natural language commands and executes them as robot actions via IK and PyBullet. Implements the same pipeline as Google DeepMind's RT-2 — input: (text + world state), output: joint commands.

**Skills:** Embodied AI | RT-2 Architecture | Behavior Cloning | NLP | ROS 2 | PyBullet

---

## 🧠 All 9 Topics Covered

| # | Topic | Key Concepts | Code |
|---|-------|-------------|------|
| 1 | ROS 2 | Nodes, Topics, Services, Launch, tf2, Parameters | `src/robot_nodes/` |
| 2 | Simulation | Gazebo Harmonic, SDF robot, ROS-Gazebo bridge, ARM64 | `src/` |
| 3 | SLAM | EKF-SLAM, Graph SLAM, occupancy grid, loop closure | `src/` |
| 4 | Motion Planning | Dijkstra, A\* with heuristic, RRT | `projects/project1_autonomous_navigation/` |
| 5 | Control Systems | PID (P+I+D), closed loop, tuning | `projects/project1_autonomous_navigation/` |
| 6 | Kinematics | FK equations, IK, DH parameters, Jacobian | `projects/project2_arm_visual_grasping/` |
| 7 | Perception | OpenCV HSV, YOLOv8 80 classes, pixel→robot coords | `projects/project2_arm_visual_grasping/` |
| 8 | C++ | rclcpp, templates, SharedPtr, CMake | `src/cpp_nodes/` |
| 9 | Embodied AI | RT-2, behavior cloning, LeRobot, LLM robot control | `projects/project3_embodied_ai_agent/` |

---

## 🛠️ System

- **Hardware:** Snapdragon X Elite ARM64 — all code tested on edge hardware, not cloud
- **OS:** Ubuntu 24.04 (WSL2)
- **ROS:** ROS 2 Humble
- **Simulation:** Gazebo Harmonic 8.x

---

## 👩‍💻 Author

**Lasya N S** | Robotics & AI Engineering | BIT Bangalore, VTU | CGPA 9.0

📧 lasyaa1717@gmail.com | 🔗 [LinkedIn](https://linkedin.com/in/lasyasuresh)
