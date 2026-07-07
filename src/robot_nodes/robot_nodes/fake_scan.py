import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import math
import time

class FakeLidar(Node):
    def __init__(self):
        super().__init__('fake_lidar')
        self.publisher_ = self.create_publisher(LaserScan, '/scan', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.angle = 0.0
        self.get_logger().info('Fake LIDAR started!')

    def timer_callback(self):
        # Publish fake laser scan
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'base_link'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = math.pi / 180
        scan.time_increment = 0.0
        scan.range_min = 0.1
        scan.range_max = 10.0

        # 360 distance readings — simulate walls at varying distances
        ranges = []
        for i in range(360):
            angle = -math.pi + i * (math.pi / 180)
            # Simulate rectangular room
            if abs(math.cos(angle)) > abs(math.sin(angle)):
                dist = abs(3.0 / math.cos(angle))
            else:
                dist = abs(3.0 / math.sin(angle))
            dist = min(dist, 10.0)
            ranges.append(dist)
        scan.ranges = ranges
        self.publisher_.publish(scan)

        # Publish robot transform
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = math.cos(self.angle) * 0.5
        t.transform.translation.y = math.sin(self.angle) * 0.5
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)
        self.angle += 0.02

def main(args=None):
    rclpy.init(args=args)
    node = FakeLidar()
    rclpy.spin(node)
    rclpy.shutdown()
