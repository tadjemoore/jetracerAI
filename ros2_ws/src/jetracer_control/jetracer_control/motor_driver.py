#modified from https://github.com/dusty-nv/jetbot_ros/blob/master/jetbot_ros/motors.py
#and https://github.com/dusty-nv/jetbot_ros/blob/master/jetbot_ros/motors_waveshare.py
import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDrive
from jetracer_control.ackermann_controller import AckermannController
from jetracer_control.hardware_interface import MotorHardwareInterface

class MotorController(Node):
    def __init__(self):
        super().__init__('motor_driver')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x10)
        self.declare_parameter('servo_channel', 0) #channel for steering
        self.declare_parameter('servo_min_angle', 30) #steering angles degrees
        self.declare_parameter('servo_max_angle', 150)
        self.declare_parameter('wheelbase', 0.034)
        self.declare_parameter('track_width', 0.1652)
        self.declare_parameter('cmd_topic', 'cmd_drive')

        # params
        bus = self.get_parameter('i2c_bus').value
        addr = self.get_parameter('i2c_address').value
        servo_channel = self.get_parameter('servo_channel').value
        servo_min = self.get_parameter('servo_min_angle').value
        servo_max = self.get_parameter('servo_max_angle').value
        wheelbase = self.get_parameter('wheelbase').value
        track_width = self.get_parameter('track_width').value
        cmd_topic = self.get_parameter('cmd_topic').value

        self.ackermann = AckermannController(wheelbase, track_width)
        self.hardware = MotorHardwareInterface(bus, addr, servo_channel, servo_min, servo_max)
        self.sub = self.create_subscription(
            AckermannDrive,
            cmd_topic,
            self.drive_callback,
            10,
        )

        self.get_logger().info(f"Motor/Servo ready, listening on {self.get_parameter('cmd_topic').value}")

    def drive_callback(self, msg: AckermannDrive):
        # speed[-1,1] steering [1,-1]
        speed = max(min(msg.speed, 1.0), -1.0) #throttle
        steering = max(min(msg.steering_angle, 1.0), -1.0) #steering

        velocity_left, velocity_right = self.ackermann.compute_wheel_speeds(speed, steering)

        try:
            self.hardware.set_motor_and_steering(velocity_left, velocity_right, steering)
        except Exception as e:
            self.get_logger().warn(f"Hardware error: {e}")

    def destroy_node(self):
        self.hardware.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = MotorController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()