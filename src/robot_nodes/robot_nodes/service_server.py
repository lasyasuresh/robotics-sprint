import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool

class RobotServiceServer(Node):
    def __init__(self):
        super().__init__('robot_service_server')
        self.srv = self.create_service(
            SetBool,
            'robot_activate',
            self.handle_request)
        self.get_logger().info('Service server ready!')

    def handle_request(self, request, response):
        if request.data == True:
            response.success = True
            response.message = 'Robot ACTIVATED!'
            self.get_logger().info('Robot has been activated!')
        else:
            response.success = False
            response.message = 'Robot DEACTIVATED!'
            self.get_logger().info('Robot has been deactivated!')
        return response

def main(args=None):
    rclpy.init(args=args)
    node = RobotServiceServer()
    rclpy.spin(node)
    rclpy.shutdown()
