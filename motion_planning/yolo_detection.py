from ultralytics import YOLO
import cv2
import numpy as np

# Download and load YOLOv8 nano model (smallest, fastest)
# First run downloads ~6MB model automatically
print("Loading YOLO model...")
model = YOLO('yolov8n.pt')  # nano = smallest/fastest version
print("YOLO model loaded!")

# ── TEST 1: Detect objects in a synthetic scene ──────
print("\n=== Test 1: Synthetic Scene ===")

# Create a test image with shapes
test_image = np.zeros((480, 640, 3), dtype=np.uint8)
test_image[:] = (200, 200, 200)  # grey background

# Draw some shapes
cv2.rectangle(test_image, (100, 100), (300, 300), (0, 0, 255), -1)
cv2.circle(test_image, (450, 200), 80, (0, 255, 0), -1)
cv2.rectangle(test_image, (400, 350), (580, 450), (255, 0, 0), -1)

# Run YOLO detection
results = model(test_image, verbose=False)

print(f"Detections on synthetic image: {len(results[0].boxes)}")

# ── TEST 2: Detect from webcam or image file ─────────
print("\n=== Test 2: YOLO on real image ===")

# Create a more realistic test scene
scene = np.ones((480, 640, 3), dtype=np.uint8) * 150

# Add rectangular objects that look more like real things
cv2.rectangle(scene, (50, 150), (200, 380), (80, 60, 40), -1)    # dark box
cv2.rectangle(scene, (250, 200), (450, 420), (200, 180, 160), -1) # light box
cv2.rectangle(scene, (480, 100), (620, 300), (60, 80, 200), -1)   # blue box
cv2.ellipse(scene, (300, 100), (80, 40), 0, 0, 360, (50, 50, 50), -1) # dark ellipse

results = model(scene, verbose=False)
result_image = results[0].plot()  # draws boxes on image

print(f"Objects detected: {len(results[0].boxes)}")

for box in results[0].boxes:
    class_id = int(box.cls[0])
    confidence = float(box.conf[0])
    class_name = model.names[class_id]
    x1, y1, x2, y2 = map(int, box.xyxy[0])
    cx = (x1 + x2) // 2
    cy = (y1 + y2) // 2
    print(f"  {class_name}: confidence={confidence:.2f}, center=({cx},{cy})")

cv2.imshow('YOLO Detection Results', result_image)
cv2.waitKey(3000)
cv2.destroyAllWindows()

# ── SHOW YOLO CAPABILITIES ───────────────────────────
print("\n=== YOLO can detect these 80 classes ===")
print("First 20 classes:")
for i in range(20):
    print(f"  {i}: {model.names[i]}")

print("\nRelevant for robotics:")
robotics_classes = ['person', 'bottle', 'cup', 'bowl',
                    'chair', 'laptop', 'mouse', 'keyboard',
                    'cell phone', 'book', 'scissors']
for cls in robotics_classes:
    for id, name in model.names.items():
        if name == cls:
            print(f"  ID {id}: {name}")

print("\nYOLO ready for robot vision!")
print("Next: combine YOLO detection with PyBullet arm reaching!")
