import pybullet as p
import pybullet_data
import time
import numpy as np

# Connect to physics server with GUI
physicsClient = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.8)

# Load ground plane
planeId = p.loadURDF("plane.urdf")

# Load a robot arm — KUKA iiwa (built into pybullet_data)
robot_start_pos = [0, 0, 0]
robot_id = p.loadURDF("kuka_iiwa/model.urdf", robot_start_pos, useFixedBase=True)

# Get number of joints
num_joints = p.getNumJoints(robot_id)
print(f"Robot has {num_joints} joints")

for i in range(num_joints):
    joint_info = p.getJointInfo(robot_id, i)
    print(f"Joint {i}: {joint_info[1].decode('utf-8')}")

# Set camera view
p.resetDebugVisualizerCamera(
    cameraDistance=2.0,
    cameraYaw=50,
    cameraPitch=-30,
    cameraTargetPosition=[0, 0, 0.5]
)

# Simulate for a while, move joints
print("\nMoving joints...")
for step in range(1000):
    # Move joint 0 and joint 3 in a sine wave pattern
    angle1 = np.sin(step * 0.01) * 1.0
    angle2 = np.cos(step * 0.01) * 0.5
    
    p.setJointMotorControl2(robot_id, 0, p.POSITION_CONTROL, targetPosition=angle1)
    p.setJointMotorControl2(robot_id, 3, p.POSITION_CONTROL, targetPosition=angle2)
    
    p.stepSimulation()
    time.sleep(1./240.)  # 240 Hz simulation

print("Simulation complete! Press Ctrl+C to exit.")
time.sleep(5)
p.disconnect()
