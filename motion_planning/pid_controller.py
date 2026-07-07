import matplotlib.pyplot as plt
import numpy as np

class PIDController:
    def __init__(self, kp, ki, kd, dt=0.01):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt
        
        self.integral = 0
        self.previous_error = 0
    
    def compute(self, target, actual):
        # Calculate error
        error = target - actual
        
        # Proportional term
        p_term = self.kp * error
        
        # Integral term — accumulate error over time
        self.integral += error * self.dt
        i_term = self.ki * self.integral
        
        # Derivative term — rate of change of error
        derivative = (error - self.previous_error) / self.dt
        d_term = self.kd * derivative
        
        # Save error for next iteration
        self.previous_error = error
        
        # Total output
        output = p_term + i_term + d_term
        
        return output, p_term, i_term, d_term


class SimpleMotor:
    """Simulates a real motor with inertia and friction"""
    def __init__(self):
        self.velocity = 0
        self.mass = 1.0
        self.friction = 0.5
    
    def apply_power(self, power, dt=0.01):
        # Simple physics: F = ma, with friction opposing motion
        friction_force = -self.friction * self.velocity
        net_force = power + friction_force
        acceleration = net_force / self.mass
        self.velocity += acceleration * dt
        return self.velocity


def simulate(kp, ki, kd, target_speed=5.0, duration=5.0, dt=0.01):
    pid = PIDController(kp, ki, kd, dt)
    motor = SimpleMotor()
    
    time_steps = int(duration / dt)
    
    times = []
    actual_speeds = []
    p_terms = []
    i_terms = []
    d_terms = []
    
    for i in range(time_steps):
        t = i * dt
        
        # PID calculates required power
        power, p, i_t, d = pid.compute(target_speed, motor.velocity)
        
        # Apply power to motor, get new velocity
        new_velocity = motor.apply_power(power, dt)
        
        times.append(t)
        actual_speeds.append(new_velocity)
        p_terms.append(p)
        i_terms.append(i_t)
        d_terms.append(d)
    
    return times, actual_speeds, p_terms, i_terms, d_terms


def visualize_pid_comparison():
    target = 5.0
    
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    
    # ── P only ──
    t, speeds, p, i, d = simulate(kp=2.0, ki=0.0, kd=0.0, target_speed=target)
    axes[0,0].plot(t, speeds, label='Actual Speed', color='blue', linewidth=2)
    axes[0,0].axhline(target, color='red', linestyle='--', label='Target')
    axes[0,0].set_title('P only (Kp=2.0) — Steady-state error!', fontweight='bold')
    axes[0,0].set_xlabel('Time (s)')
    axes[0,0].set_ylabel('Speed (rad/s)')
    axes[0,0].legend()
    axes[0,0].grid(True, alpha=0.3)
    
    # ── P + I ──
    t, speeds, p, i, d = simulate(kp=2.0, ki=1.0, kd=0.0, target_speed=target)
    axes[0,1].plot(t, speeds, label='Actual Speed', color='green', linewidth=2)
    axes[0,1].axhline(target, color='red', linestyle='--', label='Target')
    axes[0,1].set_title('P + I (Kp=2.0, Ki=1.0) — Reaches target, slight overshoot', fontweight='bold')
    axes[0,1].set_xlabel('Time (s)')
    axes[0,1].set_ylabel('Speed (rad/s)')
    axes[0,1].legend()
    axes[0,1].grid(True, alpha=0.3)
    
    # ── P + I + D (well tuned) ──
    t, speeds, p, i, d = simulate(kp=2.0, ki=1.0, kd=0.3, target_speed=target)
    axes[1,0].plot(t, speeds, label='Actual Speed', color='purple', linewidth=2)
    axes[1,0].axhline(target, color='red', linestyle='--', label='Target')
    axes[1,0].set_title('P + I + D (Kp=2.0, Ki=1.0, Kd=0.3) — Smooth!', fontweight='bold')
    axes[1,0].set_xlabel('Time (s)')
    axes[1,0].set_ylabel('Speed (rad/s)')
    axes[1,0].legend()
    axes[1,0].grid(True, alpha=0.3)
    
    # ── Bad tuning — too aggressive ──
    t, speeds, p, i, d = simulate(kp=15.0, ki=5.0, kd=0.0, target_speed=target)
    axes[1,1].plot(t, speeds, label='Actual Speed', color='orange', linewidth=2)
    axes[1,1].axhline(target, color='red', linestyle='--', label='Target')
    axes[1,1].set_title('Bad tuning (Kp=15, Ki=5) — Oscillates wildly!', fontweight='bold')
    axes[1,1].set_xlabel('Time (s)')
    axes[1,1].set_ylabel('Speed (rad/s)')
    axes[1,1].legend()
    axes[1,1].grid(True, alpha=0.3)
    
    plt.suptitle('PID Controller — Effect of Each Term', fontsize=15, fontweight='bold')
    plt.tight_layout()
    plt.savefig('pid_comparison.png', dpi=150, bbox_inches='tight')
    plt.show()


if __name__ == '__main__':
    visualize_pid_comparison()