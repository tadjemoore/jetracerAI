import rclpy
from rclpy.node import Node

class OledDisplayNode(Node):
    def __init__(self):
        super().__init__('oled_display_node')
        TODO = "Implement OLED display updates and data"

    def publish_display_data(self):
        display_msg = OledDisplay()
        TODO = "Implement display message content, \
               handle OLED display updates, \
               and publish the display message"
        self.publisher_.publish(display_msg)
def main(args=None):
    rclpy.init(args=args)
    node = OledDisplayNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()