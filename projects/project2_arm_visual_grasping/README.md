# Project 2: 6-DOF Arm with Visual Grasping

![PyBullet](https://img.shields.io/badge/PyBullet-Simulation-orange?style=flat-square)
![OpenCV](https://img.shields.io/badge/OpenCV-4.x-green?style=flat-square)
![YOLOv8](https://img.shields.io/badge/YOLOv8-Detection-purple?style=flat-square)
![Python](https://img.shields.io/badge/Python-3.10-blue?style=flat-square)

A 6 degree-of-freedom robot arm simulation that uses Forward and Inverse Kinematics to reach target poses. Integrated with OpenCV for visual object detection — arm autonomously reaches for detected objects.

## What It Does

1. Simulates a KUKA 6-DOF arm in PyBullet physics engine
2. Computes Forward Kinematics — given joint angles, find end effector position
3. Computes Inverse Kinematics — given target position, find required joint angles
4. Detects colored objects using OpenCV HSV color detection
5. Converts pixel coordinates to 3D robot coordinates
6. Arm autonomously reaches for the detected object

## Files

| File | Description |
|------|-------------|
| `kinematics.py` | Forward and Inverse Kinematics math from scratch |
| `pybullet_ik.py` | PyBullet simulation with IK solver |
| `pybullet_arm.py` | Full arm simulation with joint control |
| `vision_arm.py` | OpenCV detection connected to arm control |
| `opencv_basics.py` | HSV color detection pipeline |

## Results

### Forward Kinematics Visualization

![Forward Kinematics](forward_kinematics.png)

Given joint angles as input, compute exactly where the end effector will be in 3D space.

### Inverse Kinematics Solution

![Inverse Kinematics](inverse_kinematics.png)

Given a target position in 3D space, compute the joint angles required to reach it.

### Arm Reaching for Detected Object

![Arm Reaching](arm_reaching_final.png)

Full pipeline: camera detects colored object, converts to 3D coordinates, IK solver computes joint angles, arm executes the motion.

## How It Works

### Forward Kinematics
FK answers: given these joint angles, where is the end effector?

Each joint transforms the coordinate frame using rotation and translation matrices. The final end effector position is the product of all joint transforms chained together using DH parameters.

### Inverse Kinematics
IK answers: to reach this target position, what joint angles do I need?

This is the harder problem — one target position can have multiple IK solutions (like how your arm can reach the same point with elbow up or elbow down). The solver finds the optimal solution minimizing joint movement.

### Vision Pipeline
1. Capture frame from camera
2. Convert BGR to HSV color space
3. Apply color mask to isolate target object
4. Find contours and compute centroid in pixels
5. Convert pixel (u, v) to 3D robot coordinates using depth
6. Feed 3D coordinates to IK solver
7. Execute joint angles in PyBullet

## Limitations

- Uses PyBullet's built-in IK solver — analytical IK from scratch is the next step
- HSV detection is lighting-sensitive — YOLO detection integrated separately in yolo_detection.py
- Simulation only — real robot would need calibration between camera and robot frames

## Setup

```bash
pip install pybullet opencv-python numpy
python3 pybullet_ik.py
python3 vision_arm.py
```
