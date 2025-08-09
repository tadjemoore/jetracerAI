import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3
from jetracer_common.rp2040_interface import RP2040Interface
TODO = "code quality can be improved"

class ImuSensorNode(Node):
    def __init__(self):
        super().__init__('imu_sensor_node')
        self.declare_parameter('i2c_bus', 7)
        self.declare_parameter('i2c_address', 0x40)
        self.declare_parameter('topic', 'imu/data_raw')
        self.declare_parameter('rate', 50.0) #50.0 hz
        self.declare_parameter('frame_id', 'imu_link')

        bus = self.get_parameter('i2c_bus').value
        addr = self.get_parameter('i2c_address').value
        topic = self.get_parameter('topic').value
        frame_id = self.get_parameter('frame_id').value
        self.frame_id = frame_id

        self.rp2040 = RP2040Interface(bus_num=bus, addr=addr) 
        self.publisher = self.create_publisher(Imu, topic, 10)

        timer_period = 1.0 / self.get_parameter('rate').value
        self.timer = self.create_timer(timer_period, self.publish_imu)
        self.get_logger().info(f"IMU node started at {self.get_parameter('rate').value}Hz, publishing to {topic}")

    def publish_imu(self):
        try:
            ax, ay, az, gx, gy, gz = self.rp2040.read_imu()
            msg = Imu()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id

            msg.linear_acceleration.x = float(ax)
            msg.linear_acceleration.y = float(ay)
            msg.linear_acceleration.z = float(az)
            msg.linear_acceleration_covariance[1e-2, 0.0, 0.0,
                                               0.0, 0.0, 0.0,
                                               0.0, 0.0, 0.0,]

            msg.angular_velocity.x = float(gx)
            msg.angular_velocity.y = float(gy)
            msg.angular_velocity.z = float(gz)
            msg.angular_velocity_covariance[1e6, 0.0, 0.0,
                                            0.0, 1e6, 0.0,
                                            0.0, 0.0, 1e6]

            msg.orientation_covariance[-1.0] * 9 #orientation not avaliabe

            self.publisher.publish(msg)
        except Exception as e:
            self.get_logger().warn(f"IMU read failed: {e}")

    def destroy_node(self):
        self.rp2040.close()
        super().destroy_node()    
    
def main(args=None):
    rclpy.init(args=args)
    node = ImuSensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()