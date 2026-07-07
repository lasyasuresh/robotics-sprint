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
    Simulates an Embodied AI agent that:
    1. Receives natural language commands
    2. Interprets them into robot actions
    3. Executes actions in simulation
    
    In real RT-2/LeRobot: step 2 uses a large neural network
    Here we use rule-based parsing to demonstrate the concept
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
        Parse natural language → structured action
        
        In RT-2: this is done by a 55-billion parameter
        Vision-Language Model
        Here: simple rule-based parsing for demonstration
        """
        command = command.lower().strip()
        
        # Detect action type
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
        
        # Detect target object
        target = None
        for obj_name in self.world_objects:
            if obj_name in command:
                target = obj_name
                break
        
        return {'action': action_type, 'target': target, 'raw': command}
    
    def execute_action(self, parsed_action):
        """Execute the understood action in simulation"""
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
        """Move end effector to target position using IK"""
        joint_angles = p.calculateInverseKinematics(
            self.robot_id,
            self.end_effector,
            target_pos,
            maxNumIterations=200,
            residualThreshold=0.001
        )
        
        for i in range(self.num_joints):
            p.setJointMotorControl2(
                self.robot_id, i,
                p.POSITION_CONTROL,
                targetPosition=joint_angles[i],
                force=500
            )
        
        # Simulate movement
        for _ in range(480):
            p.stepSimulation()
            time.sleep(1./240.)
        
        self.current_position = target_pos
    
    def _wave(self):
        """Wave motion — move joint 0 back and forth"""
        for wave in range(3):
            # Wave right
            p.setJointMotorControl2(
                self.robot_id, 0,
                p.POSITION_CONTROL,
                targetPosition=0.8, force=500)
            for _ in range(120):
                p.stepSimulation()
                time.sleep(1./240.)
            
            # Wave left
            p.setJointMotorControl2(
                self.robot_id, 0,
                p.POSITION_CONTROL,
                targetPosition=-0.8, force=500)
            for _ in range(120):
                p.stepSimulation()
                time.sleep(1./240.)
    
    def chat(self, command):
        """Main interface — give command, robot executes"""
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
    vis = p.createVisualShape(p.GEOM_SPHERE,
                               radius=0.05, rgbaColor=color)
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
    "what is the weather today",  # unknown command demo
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
