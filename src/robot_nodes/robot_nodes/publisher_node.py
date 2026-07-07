import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class RobotPublisher(Node):
    def __init__(self):
        super().__init__('robot_publisher')
        
        self.declare_parameter('publish_rate', 1.0)
        self.declare_parameter('robot_name', 'RoboLasya')
        
        rate = self.get_parameter('publish_rate').value
        self.robot_name = self.get_parameter('robot_name').value
        
        self.publisher_ = self.create_publisher(String, 'robot_status', 10)
        self.timer = self.create_timer(rate, self.timer_callback)
        self.count = 0
        self.get_logger().info(f'{self.robot_name} publisher started!')

    def timer_callback(self):
        msg = String()
        msg.data = f'{self.robot_name} alive! Count: {self.count}'
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publishing: {msg.data}')
        self.count += 1

def main(args=None):
    rclpy.init(args=args)
    node = RobotPublisher()
    rclpy.spin(node)
    rclpy.shutdown()
