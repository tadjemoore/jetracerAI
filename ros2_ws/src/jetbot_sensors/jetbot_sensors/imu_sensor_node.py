import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import smbus2
import math
TODO = "smbus2 is not installed, \
        code quality can be improved"

class ImuSensorNode(Node):
    def __init__(self):
        super().__init__('imu_sensor_node')
        self.publisher_ = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.timer = self.create_timer(0.1, self.read_and_publish_imu_data)
        self.bus = smbus2.SMBus(1)  # Use the appropriate bus number
        self.address = 0x68  # I2C address of the IMU sensor
        self.bus.write_byte_data(self.address, 0x6B, 0)  # Wake up the IMU sensor (MPU-6050)

    def read_word(self, reg):
        high = self.bus.read_byte_data(self.address, reg)
        low = self.bus.read_byte_data(self.address, reg + 1)
        value = (high << 8) + low
        if value >= 0x8000:
            return value -((65535 - value)+1)
        else:
            return value
        
    def read_and_publish_imu_data(self):
        TODO = "add error handling"
        imu_msg = Imu()

        # Accelerometer scale factor = 16384 for +- 2g
        imu_msg.linear_acceleration.x = self.read_word(0x3B) / 16384.0 * 9.80665  # Convert to m/s^2
        imu_msg.linear_acceleration.y = self.read_word(0x3D) / 16384.0 * 9.80665
        imu_msg.linear_acceleration.z = self.read_word(0x3F) / 16384.0 * 9.80665

        # Gyroscope scale factor = 131 for +- 250 degrees/s
        imu_msg.angular_velocity.x = self.read_word(0x43) / 131.0 * (math.pi / 180.0)  # Convert to rad/s
        imu_msg.angular_velocity.y = self.read_word(0x45) / 131.0 * (math.pi / 180.0)
        imu_msg.angular_velocity.z = self.read_word(0x47) / 131.0 * (math.pi / 180.0)

        self.publiser_.publish(imu_msg)
    
    def main(args=None):
        rclpy.init(args=args)
        node = ImuSensorNode()
        rclpy.spin(node)
        node.destroy_node()
        rclpy.shutdown()