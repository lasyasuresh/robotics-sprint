"""
embodied_ai.py — Embodied AI Robot Agent (RT-2 Architecture)
=============================================================
Demonstrates the Embodied AI pipeline:
    Natural Language Command → Command Parser → IK Solver → Robot Executes

This implements the SAME architecture as Google DeepMind's RT-2 (2023):
    Input:  text command + world state
    Output: robot joint commands

The difference:
    RT-2       → 55 billion parameter Vision-Language Model understands commands
    This file  → rule-based keyword parser understands commands
    Architecture is identical. Intelligence of understanding step differs.

Pipeline:
    1. understand_command()  — parse text → {action, target}
    2. execute_action()      — map action+target → 3D coordinates
    3. _move_to()            — IK solver → joint angles → PyBullet executes

World Model:
    In real RT-2: camera image + VLM gives world understanding
    Here: hardcoded object positions simulate world knowledge

Author: Lasya N S | BIT Bangalore
Part of: 14-Day Robotics Sprint — Project 3
GitHub: github.com/lasyasuresh/robotics-sprint
Reference: RT-2 paper — https://arxiv.org/abs/2307.15818
"""

import os
import time
import pybullet as p
import pybullet_data
import numpy as np

# ── SIMPLE LLM ROBOT CONTROLLER ─────────────────────
# Simulates how RT-2 and LeRobot work:
# Natural language → parsed action → robot executes

class EmbodiedRobotAgent:
    """
    Embodied AI agent that accepts natural language commands and executes
    them as physical robot actions in PyBullet simulation.

    Implements the same pipeline as Google DeepMind's RT-2:
        text + world_state → understand → joint_commands → execute

    Attributes:
        robot_id (int): PyBullet robot body ID
        num_joints (int): Number of controllable joints (KUKA has 7)
        world_objects (dict): Known objects and their 3D positions
        current_position (list): Current end effector position [x, y, z]

    Example:
        agent = EmbodiedRobotAgent(robot_id, num_joints)
        agent.chat("pick up the red cup")   # arm moves to red cup
        agent.chat("wave hello")             # arm waves 3 times
        agent.chat("go home")               # arm returns to home position
    """

    def __init__(self, robot_id, num_joints):
        self.robot_id = robot_id
        self.num_joints = num_joints
        self.end_effector = num_joints - 1

        # Robot's knowledge of the world
        # In real embodied AI: this comes from camera + VLM
        self.world_objects = {
            'red cup':     [0.4, 0.1, 0.3],
            'blue bottle': [0.3, -0.2, 0.3],
            'laptop':      [0.2, 0.3, 0.3],
            'home':        [0.0, 0.0, 0.6],
        }

        self.current_position = [0.0, 0.0, 0.6]
        print("Embodied AI Robot Agent initialized!")
        print(f"Known objects: {list(self.world_objects.keys())}\n")

    def understand_command(self, command):
        """
        Parse natural language command into structured action dict.

        This is the key step where RT-2 and this agent differ:
            RT-2:      55B VLM processes image + text → understands anything
            This code: keyword matching → understands predefined actions only

        Supported actions: pick, place, home, wave, stop
        Supported objects: red cup, blue bottle, laptop, home

        Args:
            command (str): Natural language command e.g. "pick up the red cup"

        Returns:
            dict: {
                'action': str,  # 'pick' | 'place' | 'home' | 'wave' | 'stop' | 'unknown'
                'target': str,  # object name or None
                'raw':    str   # original command
            }

        Example:
            understand_command("grab the blue bottle")
            → {'action': 'pick', 'target': 'blue bottle', 'raw': 'grab the blue bottle'}
        """
        command = command.lower().strip()

        # Detect action type from keywords
        if any(word in command for word in ['pick', 'grab', 'take', 'get']):
            action_type = 'pick'
        elif any(word in command for word in ['place', 'put', 'move to', 'go to']):
            action_type = 'place'
        elif any(word in command for word in ['home', 'reset', 'return']):
            action_type = 'home'
        elif any(word in command for word in ['wave', 'hello', 'greet']):
            action_type = 'wave'
        elif any(word in command for word in ['stop', 'halt', 'freeze']):
            action_type = 'stop'
        else:
            action_type = 'unknown'

        # Detect target object from known world objects
        target = None
        for obj_name in self.world_objects:
            if obj_name in command:
                target = obj_name
                break

        return {'action': action_type, 'target': target, 'raw': command}

    def execute_action(self, parsed_action):
        """
        Execute structured action in PyBullet simulation.

        Maps parsed action + target → 3D world coordinates → _move_to()

        Args:
            parsed_action (dict): Output from understand_command()
                {'action': str, 'target': str, 'raw': str}

        Returns:
            str: Human-readable result message
        """
        action = parsed_action['action']
        target = parsed_action['target']

        print(f"Understanding: action='{action}', target='{target}'")

        if action == 'pick' and target:
            target_pos = self.world_objects[target]
            print(f"Moving to pick up {target} at {target_pos}")
            self._move_to(target_pos)
            return f"Picked up {target}"

        elif action == 'place' and target:
            target_pos = self.world_objects[target]
            print(f"Moving to place near {target} at {target_pos}")
            self._move_to(target_pos)
            return f"Placed near {target}"

        elif action == 'home':
            print("Returning to home position")
            self._move_to(self.world_objects['home'])
            return "Returned to home"

        elif action == 'wave':
            print("Waving hello!")
            self._wave()
            return "Waved hello!"

        elif action == 'stop':
            print("Stopping all movement")
            return "Stopped"

        elif action == 'unknown':
            return f"Sorry, I don't understand: '{parsed_action['raw']}'"

        else:
            return f"Cannot execute: need a target object for {action}"

    def _move_to(self, target_pos):
        """
        Move end effector to target 3D position using PyBullet IK solver.

        Uses PyBullet's calculateInverseKinematics() to compute joint angles,
        then setJointMotorControl2() to drive each joint to target angle.

        Args:
            target_pos (list): [x, y, z] target position in robot world frame
        """
        # PyBullet IK: given target (x,y,z), compute all joint angles
        joint_angles = p.calculateInverseKinematics(
            self.robot_id,
            self.end_effector,
            target_pos,
            maxNumIterations=200,
            residualThreshold=0.001
        )

        # Send each joint to its computed target angle
        for i in range(self.num_joints):
            p.setJointMotorControl2(
                self.robot_id, i,
                p.POSITION_CONTROL,
                targetPosition=joint_angles[i],
                force=500
            )

        # Step simulation until motion completes (2 seconds at 240Hz)
        for _ in range(480):
            p.stepSimulation()
            time.sleep(1./240.)

        self.current_position = target_pos

    def _wave(self):
        """
        Execute wave motion by oscillating joint 0 three times.
        Each wave cycle: rotate right (+0.8 rad) then left (-0.8 rad).
        """
        for wave in range(3):
            p.setJointMotorControl2(
                self.robot_id, 0,
                p.POSITION_CONTROL,
                targetPosition=0.8, force=500)
            for _ in range(120):
                p.stepSimulation()
                time.sleep(1./240.)

            p.setJointMotorControl2(
                self.robot_id, 0,
                p.POSITION_CONTROL,
                targetPosition=-0.8, force=500)
            for _ in range(120):
                p.stepSimulation()
                time.sleep(1./240.)

    def chat(self, command):
        """
        Main interface — give natural language command, robot executes it.

        Args:
            command (str): Natural language command e.g. "pick up the red cup"

        Returns:
            str: Result message from execution
        """
        print(f"\nCommand: '{command}'")
        parsed = self.understand_command(command)
        result = self.execute_action(parsed)
        print(f"Result: {result}")
        return result


# ── SETUP PYBULLET ───────────────────────────────────
print("=== Embodied AI Robot Demo ===\n")
print("Setting up simulation...")

physicsClient = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.8)
p.loadURDF("plane.urdf")
robot_id = p.loadURDF("kuka_iiwa/model.urdf",
                       [0,0,0], useFixedBase=True)
num_joints = p.getNumJoints(robot_id)
p.resetDebugVisualizerCamera(1.8, 50, -30, [0,0,0.5])

# Add visual markers for objects in the world
objects_visual = {
    'red cup':     ([0.4, 0.1, 0.3],  [1, 0, 0, 1]),
    'blue bottle': ([0.3, -0.2, 0.3], [0, 0, 1, 1]),
    'laptop':      ([0.2, 0.3, 0.3],  [0.5, 0.5, 0.5, 1]),
}

for name, (pos, color) in objects_visual.items():
    vis = p.createVisualShape(p.GEOM_SPHERE, radius=0.05, rgbaColor=color)
    p.createMultiBody(0, -1, vis, pos)
    print(f"Placed {name} at {pos}")

# Create agent
agent = EmbodiedRobotAgent(robot_id, num_joints)

# ── DEMO COMMANDS ────────────────────────────────────
print("\n" + "="*50)
print("EMBODIED AI DEMO — Natural Language Commands")
print("="*50)

demo_commands = [
    "pick up the red cup",
    "go home",
    "grab the blue bottle",
    "return to home position",
    "wave hello",
    "go home",
    "what is the weather today",  # unknown command — shows graceful failure
]

for command in demo_commands:
    agent.chat(command)
    time.sleep(0.5)

print("\n=== Demo Complete! ===")
print("This demonstrates the Embodied AI pipeline:")
print("Natural Language → Understanding → Robot Action")
print("\nIn RT-2/LeRobot: the 'understand' step uses")
print("a 55B parameter Vision-Language Model instead")
print("of our rule-based parser — but the architecture is identical!")

try:
    print("\nPress Ctrl+C to exit...")
    while True:
        p.stepSimulation()
        time.sleep(1./240.)
except KeyboardInterrupt:
    pass
finally:
    p.disconnect()
