#for simulation, see RPLidar 
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import time
import math
TODO = "TEST node for dev, will be replaced with real LIDAR data acquisition code"

class LidarNode(Node):
    def __init__(self):
        super().__init__('lidar_node')

        self.publisher_ = self.create_publisher(LaserScan, '/scan', 10)

        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)

        # Simulated LIDAR parameters
        self.scan_msg = LaserScan()
        self.scan_msg.header.frame_id = 'laser_frame'
        self.angle_min = -math.pi / 2  # -90 degrees
        self.angle_max = math.pi / 2   # 90 degrees
        self.angle_increment = math.pi / 180  # 1 degree
        self.scan_msg.scan_time = timer_period
        self.range_min = 0.1  # Minimum range in meters
        self.range_max = 12.0  # Maximum range in meters

        self.num_readings = int((self.angle_max - self.angle_min) / self.angle_increment) + 1

    def timer_callback(self):
       self.scan_msg.header.stamp = self.get_clock().now().to_msg()

       self.scan_msg.ranges= [1.0 + 5.0 * math.sin(i * self.angle_increment) for i in range(self.num_readings)]
       self.publisher_.publish(self.scan_msg)
       self.get_logger().info('Publishing LIDAR scan data')
def main(args=None):
    rclpy.init(args=args)
    node = LidarNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()