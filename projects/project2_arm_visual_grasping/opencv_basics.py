import cv2
import numpy as np

# ── CREATE A FAKE CAMERA SCENE ──────────────────────
# Since we don't have a real camera, we'll create a 
# synthetic image with colored objects — same concepts apply

def create_scene():
    """Create a fake camera image with colored objects"""
    # Black background (like a table surface)
    scene = np.zeros((480, 640, 3), dtype=np.uint8)
    
    # Add colored objects (circles = objects to detect)
    cv2.circle(scene, (150, 200), 50, (0, 0, 255), -1)    # Red object
    cv2.circle(scene, (350, 300), 40, (0, 255, 0), -1)    # Green object  
    cv2.circle(scene, (500, 150), 45, (255, 0, 0), -1)    # Blue object
    cv2.circle(scene, (250, 380), 35, (0, 255, 255), -1)  # Yellow object
    
    # Add some noise to make it realistic
    noise = np.random.randint(0, 30, scene.shape, dtype=np.uint8)
    scene = cv2.add(scene, noise)
    
    return scene

def detect_color(image, color_name):
    """Detect objects of a specific color using HSV masking"""
    
    # Convert BGR to HSV (Hue Saturation Value)
    # HSV is better for color detection than RGB
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    
    # Define color ranges in HSV
    color_ranges = {
        'red':    ([0, 120, 70],   [10, 255, 255]),
        'green':  ([40, 50, 50],   [80, 255, 255]),
        'blue':   ([100, 50, 50],  [130, 255, 255]),
        'yellow': ([20, 100, 100], [40, 255, 255]),
    }
    
    lower, upper = color_ranges[color_name]
    lower = np.array(lower)
    upper = np.array(upper)
    
    # Create mask — white where color matches, black elsewhere
    mask = cv2.inRange(hsv, lower, upper)
    
    # Find contours (outlines of detected regions)
    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    detected_objects = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area > 500:  # ignore tiny noise detections
            # Get center of object
            M = cv2.moments(contour)
            if M['m00'] != 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
                detected_objects.append({
                    'color': color_name,
                    'center': (cx, cy),
                    'area': area,
                    'contour': contour
                })
    
    return detected_objects, mask

def visualize_detection(scene):
    """Detect all colors and draw results"""
    result = scene.copy()
    all_objects = []
    
    colors_to_detect = ['red', 'green', 'blue', 'yellow']
    draw_colors = {
        'red':    (0, 0, 255),
        'green':  (0, 255, 0),
        'blue':   (255, 0, 0),
        'yellow': (0, 255, 255),
    }
    
    for color in colors_to_detect:
        objects, mask = detect_color(scene, color)
        
        for obj in objects:
            cx, cy = obj['center']
            all_objects.append(obj)
            
            # Draw circle around detected object
            cv2.drawContours(result, [obj['contour']], -1,
                           draw_colors[color], 2)
            
            # Draw center point
            cv2.circle(result, (cx, cy), 5, (255, 255, 255), -1)
            
            # Label with color and position
            label = f"{color}: ({cx},{cy})"
            cv2.putText(result, label, (cx-40, cy-20),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                       (255, 255, 255), 1)
            
            print(f"Detected {color} object at pixel ({cx}, {cy}), area: {obj['area']:.0f}")
    
    return result, all_objects

# ── IMAGE PROCESSING PIPELINE ───────────────────────
print("=== OpenCV Object Detection Demo ===\n")

# Step 1: Create scene
scene = create_scene()
print("Created synthetic camera scene (640x480)")

# Step 2: Show original
cv2.imshow('Original Scene', scene)
cv2.waitKey(1000)

# Step 3: Detect objects
print("\nDetecting colored objects...")
result, objects = visualize_detection(scene)

# Step 4: Show result
cv2.imshow('Detected Objects', result)

# Step 5: Show individual color masks
hsv = cv2.cvtColor(scene, cv2.COLOR_BGR2HSV)
red_mask = cv2.inRange(hsv, np.array([0,120,70]), np.array([10,255,255]))
cv2.imshow('Red Mask', red_mask)

print(f"\nTotal objects detected: {len(objects)}")
print("\nPress any key to close windows...")
cv2.waitKey(0)
cv2.destroyAllWindows()

# ── CONVERT PIXEL TO ROBOT COORDINATES ─────────────
print("\n=== Pixel to Robot Coordinate Conversion ===")
print("This is how robot arm knows WHERE to move!\n")

def pixel_to_robot_coords(pixel_x, pixel_y,
                           image_width=640, image_height=480,
                           robot_workspace_x=(-0.5, 0.5),
                           robot_workspace_y=(-0.5, 0.5),
                           robot_z=0.3):
    """
    Convert image pixel coordinates to robot world coordinates
    This maps camera view to robot arm workspace
    """
    # Normalize pixel to 0-1 range
    norm_x = pixel_x / image_width
    norm_y = pixel_y / image_height
    
    # Map to robot workspace
    robot_x = robot_workspace_x[0] + norm_x * (robot_workspace_x[1] - robot_workspace_x[0])
    robot_y = robot_workspace_y[0] + norm_y * (robot_workspace_y[1] - robot_workspace_y[0])
    
    return [robot_x, robot_y, robot_z]

# Convert each detected object to robot coordinates
for obj in objects:
    px, py = obj['center']
    robot_coords = pixel_to_robot_coords(px, py)
    print(f"{obj['color']} object:")
    print(f"  Pixel position:  ({px}, {py})")
    print(f"  Robot position:  {[f'{c:.3f}' for c in robot_coords]}")
    print(f"  → Arm would move to: x={robot_coords[0]:.3f}, y={robot_coords[1]:.3f}, z={robot_coords[2]:.3f}\n")
