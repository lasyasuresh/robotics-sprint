import pybullet as p
import pybullet_data
import cv2
import numpy as np
import time

# ── OPENCV: DETECT OBJECT POSITION ──────────────────

def create_scene():
    scene = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.circle(scene, (200, 250), 50, (0, 0, 255), -1)   # Red object
    cv2.circle(scene, (450, 150), 40, (0, 255, 0), -1)   # Green object
    cv2.circle(scene, (350, 350), 45, (255, 0, 0), -1)   # Blue object
    noise = np.random.randint(0, 20, scene.shape, dtype=np.uint8)
    return cv2.add(scene, noise)

def detect_red_object(image):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv,
                       np.array([0, 120, 70]),
                       np.array([10, 255, 255]))
    contours, _ = cv2.findContours(mask,
                    cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    for contour in contours:
        if cv2.contourArea(contour) > 500:
            M = cv2.moments(contour)
            if M['m00'] != 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
                return (cx, cy)
    return None

def pixel_to_robot(px, py):
    robot_x = 0.3 + (px / 640) * 0.4 - 0.2
    robot_y = (py / 480) * 0.6 - 0.3
    robot_z = 0.3
    return [robot_x, robot_y, robot_z]

# ── STEP 1: DETECT OBJECT WITH OPENCV ───────────────
print("Step 1: Detecting red object with OpenCV...")
scene = create_scene()

pixel_pos = detect_red_object(scene)

if pixel_pos is None:
    print("No red object detected!")
    exit()

print(f"Red object detected at pixel: {pixel_pos}")

# Draw detection on image
result = scene.copy()
cv2.circle(result, pixel_pos, 10, (255, 255, 255), -1)
cv2.putText(result, f"Target: {pixel_pos}",
            (pixel_pos[0]-40, pixel_pos[1]-20),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,255,255), 2)
cv2.imshow('Vision System — Red Object Detected', result)
cv2.waitKey(2000)
cv2.destroyAllWindows()

# ── STEP 2: CONVERT TO ROBOT COORDINATES ────────────
robot_target = pixel_to_robot(pixel_pos[0], pixel_pos[1])
print(f"Converted to robot coordinates: {[f'{c:.3f}' for c in robot_target]}")

# ── STEP 3: MOVE ARM WITH PYBULLET IK ───────────────
print("\nStep 3: Moving robot arm to detected object...")

physicsClient = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.8)
p.loadURDF("plane.urdf")
robot_id = p.loadURDF("kuka_iiwa/model.urdf",
                       [0,0,0], useFixedBase=True)
num_joints = p.getNumJoints(robot_id)
end_effector = num_joints - 1

# Set camera view
p.resetDebugVisualizerCamera(1.5, 45, -30, [0,0,0.5])

# Create red visual sphere at target
vis = p.createVisualShape(p.GEOM_SPHERE,
                           radius=0.06,
                           rgbaColor=[1,0,0,1])
target_obj = p.createMultiBody(0, -1, vis, robot_target)

print(f"Red sphere placed at robot coords: {robot_target}")
print("Calculating IK and moving arm...")

# Calculate IK
joint_angles = p.calculateInverseKinematics(
    robot_id, end_effector, robot_target,
    maxNumIterations=500,
    residualThreshold=0.001
)

# Apply joint angles
for i in range(num_joints):
    p.setJointMotorControl2(
        robot_id, i,
        p.POSITION_CONTROL,
        targetPosition=joint_angles[i],
        force=500
    )

# Simulate arm moving
for step in range(1200):
    p.stepSimulation()
    time.sleep(1./240.)

# Check accuracy
link_state = p.getLinkState(robot_id, end_effector)
actual = link_state[0]
error = np.linalg.norm(
    np.array(robot_target) - np.array(actual))

print(f"\nTarget:  [{robot_target[0]:.3f}, {robot_target[1]:.3f}, {robot_target[2]:.3f}]")
print(f"Reached: [{actual[0]:.3f}, {actual[1]:.3f}, {actual[2]:.3f}]")
print(f"Error:   {error:.4f} meters ({error*100:.1f}mm)")
print("\nVision-guided arm reaching COMPLETE!")

try:
    print("Press Ctrl+C to exit...")
    while True:
        p.stepSimulation()
        time.sleep(1./240.)
except KeyboardInterrupt:
    pass
finally:
    p.disconnect()
