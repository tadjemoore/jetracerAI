import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
import smbus2
TODO = "smbus2 is not installed, \
        codde quality \
        I2C addresses \
        error handling needs added"

class BatteryMonitorNode(Node):
    def __init__(self):
        super().__init__('battery_monitor_node')
        self.publisher_ = self.create_publisher(BatteryState, '/battery_state', 10)
        self.timer = self.create_timer(1.0, self.read_and_publish_battery_data)
        self.bus = smbus2.SMBus(1)  # Use the appropriate bus number
        self.address = 0x40  # I2C address of the battery monitor (default is 0x40, change if needed)

    def read_register(self, reg):
        high = self.bus.read_byte_data(self.address, reg)
        low = self.bus.read_byte_data(self.address, reg + 1)
        return (high << 8) + low

    def read_and_publish_battery_voltage(self):
        msg = BatteryState()
        raw_voltage = self.read_register(0x02)  # Read the voltage register
        msg.voltage = raw_voltage * 0.00125  # Convert to volts (assuming raw value is in mV)
        self.publisher_.publish(msg)

    def read_and_publish_battery_data(self):
        battery_msg = BatteryState()
        battery_msg.voltage = self.read_and_publish_battery_voltage()
        battery_msg.percentage = 1.0  # Placeholder for percentage
        battery_msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        battery_msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        self.publisher_.publish(battery_msg)

def main(args=None):
    rclpy.init(args=args)
    node = BatteryMonitorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()