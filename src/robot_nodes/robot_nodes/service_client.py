import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool

class RobotServiceClient(Node):
    def __init__(self):
        super().__init__('robot_service_client')
        self.client = self.create_client(SetBool, 'robot_activate')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for service...')
        self.get_logger().info('Service found! Sending request...')

    def send_request(self, activate):
        request = SetBool.Request()
        request.data = activate
        future = self.client.call_async(request)
        return future

def main(args=None):
    rclpy.init(args=args)
    node = RobotServiceClient()
    future = node.send_request(True)
    rclpy.spin_until_future_complete(node, future)
    response = future.result()
    node.get_logger().info(f'Response: {response.message}')
    rclpy.shutdown()
