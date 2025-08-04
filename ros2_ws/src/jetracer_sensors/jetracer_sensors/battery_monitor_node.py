import rclpy
from rclpy.node import Node
from rclpy.publisher import Publisher
from sensor_msgs.msg import BatteryState
from jetracer_common.jetracer_common.rp2040_interface import RP2040Interface

class BatteryMonitorNode(Node):
    def __init__(self):
        super().__init__('battery_monitor')
        self.declare_parameter('i2c_bus',1)
        self.declare_parameter('i2c_address', 0x10)
        self.declare_parameter('topic', 'battery_state')
        self.declare_parameter('rate', 1.0) # 1 hz

        bus = self.get_parameter('i2c_bus').value
        addr = self.get_parameter('i2c_address').value
        self.rp2040 = RP2040Interface(bus_num=bus, addr=addr)

        self.pub = self.create_publisher(BatteryState, self.get_parameter('topic').value, 10)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.publish_battery)
        self.get_logger().info("Battery monitor started")
    
    def publish_battery(self):
        try:
            voltage = self.rp2040.read_battery()
        except Exception as e:
            self.get_logger().warn(f"Battery read failed: {e}")
            return
        
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = voltage
        msg.current = float('nan') #not implemented
        msg.capacity = float('nan')
        msg.design_capacity = float('nan')
        msg.percentage = min(max((voltage - 9.0) / (12.6 - 9.0), 0.0), 1.0) #3s Li-ion estimate
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        msg.present = True

        self.pub.publish(msg)

    def destroy_node(self):
        self.rp2040.close()
        return super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = BatteryMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()