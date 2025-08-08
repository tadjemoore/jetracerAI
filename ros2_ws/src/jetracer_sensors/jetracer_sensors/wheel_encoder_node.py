import rclpy
import time
import math
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, TransformStamped
from transforms3d.euler import euler2quat
from tf2_ros import TransformBroadcaster
from jetracer_sensors.encoder_interface import EncoderHardwareInterface
from jetracer_sensors.odometry_estimator import OdometryEstimator

class WheelEncoderNode(Node):
    def __init__(self):
        super().__init__('wheel_encoder_node')

        self.declare_parameter('i2c_bus', 0) #bus 0
        self.declare_parameter('left_i2c_address', 0x50) #left encoder address
        self.declare_parameter('right_i2c_address', 0x55) #right encoder address

        self.declare_parameter('topic', 'odom')
        self.declare_parameter('rate', 30.0) #30hz
        self.declare_parameter('wheel_radius', 0.034) #meters
        self.declare_parameter('wheel_base', 0.1652) #meters
        self.declare_parameter('ticks_per_rev', 1440) #place holder will need updating
        # covariance, taken from https://github.com/waveshare/jetbot_pro/blob/main/src/jetbot.cpp
        self.pose_covariance = [1e-9, 0, 0, 0, 0, 0,
                                    0, 1e-3, 1e-9, 0, 0, 0,
                                    0, 0, 1e6, 0, 0, 0,
                                    0, 0, 0, 1e6, 0, 0,
                                    0, 0, 0, 0, 1e6, 0,
                                    0, 0, 0, 0, 0, 1e3]
        self.twist_covariance = [1e-9, 0, 0, 0, 0, 0,
                                     0, 1e-3, 1e-9, 0, 0, 0,
                                     0, 0, 1e6, 0, 0, 0,
                                     0, 0, 0, 1e6, 0, 0,
                                     0, 0, 0, 0, 1e6, 0,
                                     0, 0, 0, 0, 0, 0.1]

        bus = self.get_parameter('i2c_bus').value
        left_addr = self.get_parameter('left_i2c_address').value
        right_addr = self.get_parameter('right_i2c_address').value
        topic = self.get_parameter('topic').value
        rate = self.get_parameter('rate').value
        wheel_radius = self.get_parameter('wheel_radius').value
        wheel_base = self.get_parameter('wheel_base').value
        ticks_per_rev = self.get_parameter('ticks_per_rev').value

        self.hardware = EncoderHardwareInterface(bus, left_addr, right_addr)
        self.odom_estimator = OdometryEstimator(wheel_radius, wheel_base, ticks_per_rev)

        self.odom_pub = self.create_publisher(Odometry, topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.timer = self.create_timer(1.0 / rate, self.update_odom)

        self.get_logger().info("Encoder Odometry Node started")

    def update_odom(self):
        now = time.time()
        try:
            left_ticks, right_ticks = self.hardware.read_ticks()
            self.get_logger().info(f"Ticks read: L={left_ticks}, R={right_ticks}")
        except Exception as e:
            self.get_logger().warn(f"Encoder read failed: {e}")
            return 
        
        x, y, theta, linear_velocity, angular_velocity, = self.odom_estimator.update(left_ticks, right_ticks, now)

        #create message
        odom_msg = Odometry()
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'
        
        odom_msg.pose.pose.position.x = x
        odom_msg.pose.pose.position.y = y

        quat = euler2quat(0, 0, theta)
        odom_msg.pose.pose.orientation = Quaternion(x=quat[1], y=quat[2], z=quat[3], w=quat[0])
        odom_msg.twist.twist.linear.x = linear_velocity
        odom_msg.twist.twist.angular.z = angular_velocity

        odom_msg.pose.covariance = [float(val) for val in self.pose_covariance]
        odom_msg.twist.covariance = [float(val) for val in self.twist_covariance ]       
        
        # broadcast TF
        transform = TransformStamped()
        transform.header.stamp = odom_msg.header.stamp
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = 0.0
        transform.transform.rotation = odom_msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

        self.odom_pub.publish(odom_msg)
        self.get_logger().info(f"Published odom at time {odom_msg.header.stamp.sec}")

    def destroy_node(self):
        self.hardware.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = WheelEncoderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()