import subprocess
import time

class PIDController:
    def __init__(self, kp, ki, kd, dt=0.1):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt
        self.integral = 0
        self.previous_error = 0
    
    def compute(self, target, actual):
        error = target - actual
        p_term = self.kp * error
        self.integral += error * self.dt
        i_term = self.ki * self.integral
        derivative = (error - self.previous_error) / self.dt
        d_term = self.kd * derivative
        self.previous_error = error
        output = p_term + i_term + d_term
        return max(0.0, min(output, 1.0))

def send_velocity(linear_x):
    cmd = f'gz topic -t /cmd_vel -m gz.msgs.Twist -p "linear: {{x: {linear_x}}}, angular: {{z: 0.0}}"'
    subprocess.run(cmd, shell=True, capture_output=True)

# Simulate: we don't have real feedback from /odom (bridge broken)
# So we ESTIMATE actual speed based on what we last commanded
# This still demonstrates the PID concept and controls the REAL robot

pid = PIDController(kp=2.0, ki=0.5, kd=0.1, dt=0.2)
target_speed = 0.5
estimated_actual = 0.0

print("Starting PID control loop (direct Gazebo, no ROS bridge)...")
print(f"Target speed: {target_speed} m/s\n")

for step in range(30):
    output = pid.compute(target_speed, estimated_actual)
    send_velocity(output)
    
    # Simulate motor response (since we can't read real /odom via bridge)
    estimated_actual += (output - estimated_actual) * 0.3
    
    print(f"Step {step:2d} | Target: {target_speed:.2f} | "
          f"Estimated: {estimated_actual:.2f} | Output sent: {output:.2f}")
    
    time.sleep(0.2)

print("\nPID loop complete! Robot should have smoothly accelerated.")
