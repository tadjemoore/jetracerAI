import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
# node adapted from https://github.com/JetsonHacksNano/CSI-Camera/blob/master/simple_camera.py
TODO = "Implement camera initialization, \
       set up GStreamer pipeline, \
       capture images, \
       convert to ROS Image message, \
       and publish the image \
       code quality and performance"

def gstreamer_pipeline(
    sensor_id=0,
    capture_width=1920,
    capture_height=1080,
    display_width=960,
    display_height=540,
    framerate=30,
    flip_method=0,
):
    return(
        "nvarguscamerasrc sensor-id=%d ! "
        "video/x-raw(memory:NVMM), width=(int)%d, height=(int)%d, framrate(fraction)%d/1 ! "
        "nvvidconv flip-method=%d !"
        "video/x-raw, width=(int)%d, height=(int)%d, format(string)BGRx ! "
        "videoconvert ! "
        "video/x-raw, format=(string)BGR ! appsink"
        %(
            sensor_id,
            capture_width,
            capture_height,
            framerate,
            flip_method,
            display_width,
            display_height,
        )
    )

class CSICameraNode(Node):
    def __init__(self):
        super().__init__('csi_camera_node')
        self.publisher_ = self.create_publisher(Image, 'camera/image_raw', 10)
        self.bridge = CvBridge()

        # GStreamer pipeline for Jetson CSI camera
        self.cap = cv2.VideoCapture(gstreamer_pipeline(flip_method=0), cv2.CAP_GSTREAMER)

        if not self.cap.isOpened():
            self.get_logger().error("Unable to open camer")
            raise RuntimeError("Unable to open camera")
        
        timer_period = 1.0 / 3.0 #30 hz
        self.timer = self.create_timer(timer_period, self.timer_callback)

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().error('Failed to capture image from camera')
            return
        
        image_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        image_msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(image_msg)
def main(args=None):
    rclpy.init(args=args)
    node = CSICameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()