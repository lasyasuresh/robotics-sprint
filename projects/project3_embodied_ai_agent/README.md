# Project 3: Embodied AI Agent

![Python](https://img.shields.io/badge/Python-3.10-blue?style=flat-square)
![PyBullet](https://img.shields.io/badge/PyBullet-Simulation-orange?style=flat-square)
![EmbodiedAI](https://img.shields.io/badge/Embodied_AI-RT--2_Architecture-purple?style=flat-square)
![YOLOv8](https://img.shields.io/badge/YOLOv8-Detection-green?style=flat-square)

A robot agent that accepts natural language commands and executes them as physical robot actions in PyBullet simulation — implementing the same pipeline as Google DeepMind's RT-2.

## What It Does

Type a command in plain English. The robot executes it.

| Command | Parsed Action | Result |
|---------|--------------|--------|
| "pick up the red cup" | pick → red cup → [0.4, 0.1, 0.3] | Arm moves to red object |
| "grab the blue bottle" | pick → blue bottle → [0.3, -0.2, 0.3] | Arm moves to blue object |
| "go home" | home → [0.0, 0.0, 0.6] | Arm returns to home position |
| "wave hello" | wave → None | Arm waves 3 times |
| "what is the weather" | unknown | Returns: I don't understand |

## Files

| File | Description |
|------|-------------|
| `embodied_ai.py` | Main agent — command parser, IK solver, PyBullet execution |
| `yolo_detection.py` | YOLOv8 object detection pipeline |

## How It Works

The pipeline has 4 stages:

**Stage 1 — Command Parser**
Takes raw text input and extracts action type and target object.
"pick up the red cup" → {action: 'pick', target: 'red cup'}

**Stage 2 — World State Mapping**
Maps the detected object to 3D coordinates in robot space.
'red cup' → [0.4, 0.1, 0.3]

**Stage 3 — IK Solver**
Computes the 7 joint angles needed to reach the target position.
[0.4, 0.1, 0.3] → [j1, j2, j3, j4, j5, j6, j7]

**Stage 4 — Physics Execution**
Applies joint angles to the KUKA arm in PyBullet.
Robot physically moves to the target.

## Connection to RT-2

This agent and Google DeepMind's RT-2 (55 billion parameters) implement the exact same pipeline:Input: (text command + world state) → Output: robot joint commands
The difference is the command parser:
- This agent uses a rule-based parser with keyword detection
- RT-2 uses a 55B Vision-Language Model trained on internet-scale data

The architecture is identical. RT-2 just has a vastly more powerful understanding function that can generalize to any object, any instruction, in any environment — including objects never seen during training.

## What is Embodied AI

Traditional robots follow explicit programmed rules:
"if obstacle detected, turn left"

Embodied AI robots learn from demonstrations:
- Human teleoperates robot doing a task 100 times
- Neural network learns: input (image + text) → output (joint angles)
- Robot generalizes to new situations it was never explicitly programmed for

Key papers: RT-2 (Google DeepMind, 2023), RT-X (2023), pi0 (Physical Intelligence, 2024)

## Future Work

- Replace rule-based parser with Gemini API call for true language generalization
- Add real camera input instead of hardcoded object positions
- Connect to ROS 2 for full robot integration

## Setup

```bash
pip install pybullet ultralytics opencv-python numpy
python3 embodied_ai.py
```
