# Project 2: 6-DOF Arm Simulation with Visual Grasping 🦾

A robot arm simulation that uses computer vision to detect objects
and inverse kinematics to automatically reach and grasp them.

## What This Project Does
- Simulates KUKA iiwa 7-DOF robot arm in PyBullet physics engine
- Detects colored objects using OpenCV HSV color masking
- Detects real-world objects using YOLOv8 neural network
- Converts camera pixel coordinates to robot workspace coordinates
- Uses Inverse Kinematics (Jacobian method) to reach detected objects

## Tech Stack
- PyBullet (3D physics simulation)
- OpenCV (computer vision)
- YOLOv8 nano (object detection)
- NumPy (kinematics math)
- Python 3.10

## Algorithms Implemented
- **Forward Kinematics** — joint angles to end effector position
- **Inverse Kinematics** — target position to joint angles
- **Jacobian Pseudo-Inverse** — numerical IK for 7-DOF arm
- **HSV Color Detection** — robust color-based object detection
- **YOLO Object Detection** — 80-class neural network detection

## How to Run

### 1. 2D Kinematics Visualization
```bash
python3 kinematics.py
```

### 2. 3D PyBullet IK Demo
```bash
python3 pybullet_ik.py
```

### 3. OpenCV Object Detection
```bash
python3 opencv_basics.py
```

### 4. Vision-Guided Arm (Full Pipeline)
```bash
python3 vision_arm.py
```

## Results
- Arm reaches 5 different 3D targets with sub-centimeter accuracy
- OpenCV detects 4 colored objects simultaneously
- YOLO detects 80 object classes in real time
- Vision-guided pipeline: camera detects object → arm reaches it
## Demo Images

### Forward Kinematics — Joint Angles to Position
![Forward Kinematics](forward_kinematics.png)

### Inverse Kinematics — Reaching Target Positions
![Inverse Kinematics](inverse_kinematics.png)

### Arm Reaching Animation — Final Frame
![Arm Reaching](arm_reaching_final.png)
## System Requirements
```bash
pip install pybullet opencv-python ultralytics numpy
```

## Author
Lasya Suresh | BIT Bangalore | Robotics & AI Engineering
