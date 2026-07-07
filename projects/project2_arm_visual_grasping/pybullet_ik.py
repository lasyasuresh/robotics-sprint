import pybullet as p
import pybullet_data
import numpy as np
import time

# Connect to PyBullet
physicsClient = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.8)

# Load ground and robot
p.loadURDF("plane.urdf")
robot_id = p.loadURDF("kuka_iiwa/model.urdf", [0,0,0], useFixedBase=True)

# Get end effector link index
num_joints = p.getNumJoints(robot_id)
end_effector_index = num_joints - 1

print(f"Robot loaded with {num_joints} joints")
print(f"End effector index: {end_effector_index}")

# Set camera
p.resetDebugVisualizerCamera(2.0, 50, -30, [0, 0, 0.5])

# Add a visual target sphere
visual_id = p.createVisualShape(p.GEOM_SPHERE, radius=0.05,
                                 rgbaColor=[1, 0, 0, 1])
target_body = p.createMultiBody(0, -1, visual_id, [0.5, 0.3, 0.5])

def move_to_target(target_pos):
    """Use PyBullet's built-in IK to move arm to target position"""
    
    # PyBullet calculates IK automatically!
    joint_angles = p.calculateInverseKinematics(
        robot_id,
        end_effector_index,
        target_pos,
        maxNumIterations=100,
        residualThreshold=0.001
    )
    
    # Apply joint angles to robot
    for i in range(num_joints):
        p.setJointMotorControl2(
            robot_id, i,
            p.POSITION_CONTROL,
            targetPosition=joint_angles[i],
            force=500
        )
    
    return joint_angles

# List of target positions to reach
targets = [
    [0.5, 0.0, 0.5],   # target 1
    [0.3, 0.4, 0.3],   # target 2
    [0.0, 0.6, 0.6],   # target 3
    [0.4, -0.3, 0.4],  # target 4
    [0.5, 0.3, 0.5],   # back to start
]

print("\nMoving arm to targets using Inverse Kinematics...")

for idx, target in enumerate(targets):
    print(f"\nTarget {idx+1}: {target}")
    
    # Move red sphere to show target
    p.resetBasePositionAndOrientation(
        target_body, target, [0,0,0,1])
    
    # Calculate and apply IK
    angles = move_to_target(target)
    
    # Simulate for 2 seconds to let arm reach target
    for _ in range(480):  # 480 steps = 2 seconds at 240Hz
        p.stepSimulation()
        time.sleep(1./240.)
    
    # Check how close we got
    link_state = p.getLinkState(robot_id, end_effector_index)
    actual_pos = link_state[0]
    error = np.linalg.norm(np.array(target) - np.array(actual_pos))
    print(f"Actual position: [{actual_pos[0]:.3f}, {actual_pos[1]:.3f}, {actual_pos[2]:.3f}]")
    print(f"Position error: {error:.4f} meters")

print("\nIK demonstration complete!")
try:
    time.sleep(3)
except KeyboardInterrupt:
    pass
finally:
    p.disconnect()
