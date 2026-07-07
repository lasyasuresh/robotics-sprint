# Project 3: Embodied AI Robot Agent 🧠

A language-commanded robot agent that understands natural language
instructions and executes them in a physics simulation.

## What This Project Does
- Accepts natural language commands ("pick up the red cup")
- Parses commands into structured robot actions
- Executes actions using inverse kinematics in PyBullet
- Demonstrates the architecture of RT-2 and LeRobot

## Tech Stack
- PyBullet (3D physics simulation)
- Python NLP (command parsing)
- Inverse Kinematics (action execution)
- HuggingFace LeRobot (embodied AI framework)

## Architecture
Natural Language Command
│
▼
Command Parser (understand_command)
│ action type + target object
▼
Action Executor (execute_action)
│ target coordinates
▼
IK Solver (calculateInverseKinematics)
│ joint angles
▼
Physics Simulation (PyBullet)
│
▼
Robot Executes Action!
## Supported Commands
- "pick up the red cup"
- "grab the blue bottle"
- "go home" / "return to home"
- "wave hello"
- "stop"

## How to Run
```bash
python3 embodied_ai.py
```

## Connection to RT-2
In Google's RT-2 (55B parameter model):
- Command Parser = Vision-Language Model (VLM)
- Sees camera image + text instruction
- Outputs robot joint commands directly
- Generalizes to unseen objects and instructions

This project demonstrates the SAME architecture
with a rule-based parser instead of VLM.

## Results
- Robot successfully executes 7 different natural language commands
- Smooth IK-based motion for all targets
- Graceful handling of unknown commands

## Author
Lasya Suresh | BIT Bangalore | Robotics & AI Engineering
