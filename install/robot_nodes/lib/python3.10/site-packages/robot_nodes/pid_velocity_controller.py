import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math

class PIDVelocityController(Node):
    def __init__(self):
        super().__init__('pid_velocity_controller')
        
        # PID gains — tuned for smooth control
        self.kp = 2.0
        self.ki = 0.5
        self.kd = 0.1
        
        self.target_speed = 0.5  # target linear velocity m/s
        self.integral = 0.0
        self.previous_error = 0.0
        
        self.current_speed = 0.0
        
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subscription = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('PID Velocity Controller started!')
    
    def odom_callback(self, msg):
        # Get actual current speed from odometry
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.current_speed = math.sqrt(vx**2 + vy**2)
    
    def control_loop(self):
        dt = 0.1
        error = self.target_speed - self.current_speed
        
        # P term
        p_term = self.kp * error
        
        # I term
        self.integral += error * dt
        i_term = self.ki * self.integral
        
        # D term
        derivative = (error - self.previous_error) / dt
        d_term = self.kd * derivative
        
        self.previous_error = error
        
        # Total PID output
        output = p_term + i_term + d_term
        
        # Clamp output to reasonable range
        output = max(0.0, min(output, 1.0))
        
        # Send command
        msg = Twist()
        msg.linear.x = output
        self.publisher_.publish(msg)
        
        self.get_logger().info(
            f'Target: {self.target_speed:.2f} | Actual: {self.current_speed:.2f} | '
            f'Error: {error:.2f} | Output: {output:.2f}'
        )

def main(args=None):
    rclpy.init(args=args)
    node = PIDVelocityController()
    rclpy.spin(node)
    rclpy.shutdown()
