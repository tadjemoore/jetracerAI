#modified from https://github.com/dusty-nv/jetbot_ros/blob/master/jetbot_ros/motors.py
#and https://github.com/dusty-nv/jetbot_ros/blob/master/jetbot_ros/motors_waveshare.py
import rclpy
import math
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDrive
from geometry_msgs.msg import Twist
from jetracer_control.rp2040_interface import RP2040Interface
from adafruit_servokit import ServoKit
#TODO: update width and wheelbase

class MotorController(Node):
    def __init__(self):
        super().__init__('motor_driver')
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x10)
        self.declare_parameter('cmd_topic', 'cmd_drive')
        self.declare_parameter('servo_channel', 0) #channel for steering
        self.declare_parameter('servo_min_angle', 30) #steering angles degrees
        self.declare_parameter('servo_max_angle', 150)
        self.declare_parameter('wheelbase', 0.26)
        self.declare_parameter('track_width', 0.17)
        self.declare_parameter('max_speed', 1.0)

        # params
        bus = self.get_parameter('i2c_bus').value
        addr = self.get_parameter('i2c_address').value
        self.servo_channel = self.get_parameter('servo_channel').value
        self.servo_channel = self.get_parameter('servo_channel').value
        self.servo_min = self.get_parameter('servo_min_angle').value
        self.servo_max = self.get_parameter('servo_max_angle').value
        self.wheelbase = self.get_parameter('wheelbase').value
        self.track_width = self.get_parameter('track_width').value
        self.max_speed = self.get_parameter('max_speed').value

        # adafruit servokit
        self.rp2040 = RP2040Interface(bus_num=bus, addr=addr) #rp2040 interface
        self.servo_kit = ServoKit(channels=16)
        self.servo_kit[self.servo_channel].set_pulse_width_range(500,2500)
        
        self.sub = self.create_subscription(
            AckermannDrive,
            self.get_parameter('cmd_topic').value,
            self.drive_callback,
            10
        )
        self.get_logger().info(f"Motor/Servo ready, listening on {self.get_parameter('cmd_topic').value}")

    def drive_callback(self, msg: AckermannDrive):
        # speed[-1,1] steering [1,-1]
        velocity = max(min(msg.speed, 1.0), -1.0) #throttle
        delta = max(min(msg.steering_angle, 1.0), -1.0) #steering

        if abs(delta) < 1e-3: #driving in a straight line
            velocity_left = velocity_right = velocity
        else:
            Radius = self.wheelbase / math.tan(delta)
            velocity_left = velocity * (Radius - self.track_width / 2) / Radius
            velocity_right = velocity * (Radius + self.track_width/2) / Radius
        try:
            self.rp2040.set_motor_throttle(velocity_left, velocity_right) # send throttles to rp2040
            steering_angle = self._map(delta, -1.0, 1.0, self.servo_min, self.servo_max)
            self.servo_kit.servo[self.servo_channel].angle = steering_angle #set servo
            self.get_logger().debug(f"Speed left={velocity_left:.2f}, right={velocity_right:.2f}, Steering={steering_angle:.1f}")
        except Exception as e:
            self.get_logger().warn(f"Failed to send motor/servo command: {e}")

    def _map(self, x, in_min, in_max, out_min, out_max):
        return (x-in_min) * (out_max -out_min) / (in_max - in_min) + out_min
    
    def destroy_node(self):
        self.rp2040.close()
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