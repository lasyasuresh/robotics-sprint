import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class RobotSubscriber(Node):
    def __init__(self):
        super().__init__('robot_subscriber')
        self.subscription = self.create_subscription(
            String,
            'robot_status',
            self.listener_callback,
            10)
        self.get_logger().info('Subscriber started! Waiting for messages...')

    def listener_callback(self, msg):
        self.get_logger().info(f'I received: {msg.data}')

def main(args=None):
    rclpy.init(args=args)
    node = RobotSubscriber()
    rclpy.spin(node)
    rclpy.shutdown()
