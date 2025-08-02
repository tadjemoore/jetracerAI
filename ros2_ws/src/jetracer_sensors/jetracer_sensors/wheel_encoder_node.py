import rclpy
import time
import math
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, TransformStamped
from tf_transformations import quaternion_from_euler
from tf2_ros import transform_broadcaster
from jetracer_control.rp2040_interface import RP2040Interface


class WheelEncoderNode(Node):
    def __init__(self):
        super().__init__('wheel_encoder_node')
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x10)
        self.declare_parameter('topic', 'odom')
        self.declare_parameter('rate', 30.0) #30hz
        self.declare_parameter('wheel_radius', 0.034) #meters
        self.declare_parameter('wheel_base', 0.1652) #meters
        self.declare_parameter('ticks_per_rev', 1440) #place holder will need updating

        bus = self.get_parameter('i2c_bus').value
        addr = self.get_parameter('i2c_address').value
        self.rp2040 = RP2040Interface(bus_num=bus, addr=addr)

        self.odom_pub = self.create_publisher(Odometry, self.get_parameter('topic').value, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.timer = self.create_timer(1.0 / self.get_parameter('rate').value, self.update_odom)

        # car state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_left = None
        self.prev_right = None
        self.last_time = time.time()

        self.get_logger().info("Encoder Odometry Node started")

    def update_odom(self):
        now = self.get_clock().now()
        delta_time = (now - self.last_time).nanoseconds / 1e9

        if delta_time <= 0:
            return
        self.last_time = now

        try:
            left_ticks, right_ticks = self.rp2040.read_encoder()
        except Exception as e:
            self.get_logger().warn(f"Encoder read failed: {e}")
            return 
        
        if self.prev_left is None:
            self.prev_left = left_ticks
            self.prev_right = right_ticks
            return
        
        # compute delta ticks
        delta_left = left_ticks - self.prev_left
        delta_right = right_ticks - self.prev_right
        self.prev_left = left_ticks
        self.prev_right = right_ticks

        # car geometry
        wheel_radius = self.get_parameter('wheel_radius').value
        ticks_per_rev = self.get_parameter('ticks_per_rev').value
        wheel_base = self.get_parameter('wheel_base').value

        # calculate distances
        dist_left = 2 * math.pi * wheel_radius * (delta_left / ticks_per_rev)
        dist_right = 2 * math.pi * wheel_radius * (delta_right / ticks_per_rev)
        dist_center = (dist_left + dist_right) / 2.0
        dist_theta = (dist_right - dist_left) / wheel_base

        # update pose
        self.theta += dist_theta
        self.x += dist_center * math.cos(self.theta)
        self.y += dist_center * math.sin(self.theta)

        # calculate velocities
        linear_velocity = dist_center / delta_time
        angular_velocity = dist_theta / delta_time

        #create message
        odom_msg = Odometry()
        odom_msg.header.stamp = now.to_msg
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'
        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        quat = quaternion_from_euler(0, 0, self.theta)
        odom_msg.pose.pose.orientation = Quaternion(x=quat[0], y=quat[1], z=quat[2], w=quat[3])

        # twist
        odom_msg.twist.twist.linear.x = linear_velocity
        odom_msg.twist.twist.angular.z = angular_velocity

        # covariance, taken from https://github.com/waveshare/jetbot_pro/blob/main/src/jetbot.cpp
        odom_msg.pose.covariance = [1e-9, 0, 0, 0, 0, 0,
                                    0, 1e-3, 1e-9, 0, 0, 0,
                                    0, 0, 1e6, 0, 0, 0,
                                    0, 0, 0, 1e6, 0, 0,
                                    0, 0, 0, 0, 1e6, 0,
                                    0, 0, 0, 0, 0, 1e3]
        odom_msg.twist.covariance = [1e-9, 0, 0, 0, 0, 0,
                                     0, 1e-3, 1e-9, 0, 0, 0,
                                     0, 0, 1e6, 0, 0, 0,
                                     0, 0, 0, 1e6, 0, 0,
                                     0, 0, 0, 0, 1e6, 0,
                                     0, 0, 0, 0, 0, 0.1]
        self.odom_pub.publish(odom_msg)
        
        # broadcast TF
        transform = TransformStamped()
        transform.header.stamp = odom_msg.header.stamp
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.translation.z = 0.0
        transform.transform.rotation = odom_msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

    def destroy_node(self):
        self.rp2040.close()
        return super().destroy_node()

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