import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

class WheelOdometryNode(Node):
    def __init__(self):
        super().__init__('wheel_odometry_node')
        self.publisher_ = self.create_publisher(Odometry, '/wheel_odometry', 10)
        self.timer = self.create_timer(0.1, self.publish_odometry_data)

    def publish_odometry_data(self):
        odom_msg = Odometry()
        TODO = "Implement odometry calculations, \
               set position and orientation, \
               handle wheel encoders, \
               and publish the odometry message"
    
def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometryNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()