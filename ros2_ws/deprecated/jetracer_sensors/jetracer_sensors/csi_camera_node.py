import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
# node adapted from https://github.com/JetsonHacksNano/CSI-Camera/blob/master/simple_camera.py

def gstreamer_pipeline(
    sensor_id=0,
    capture_width=1280,
    capture_height=720,
    display_width=960,
    display_height=540,
    framerate=60,
    flip_method=0,
):
    return(
        "nvarguscamerasrc sensor-id=%d ! "
        "video/x-raw(memory:NVMM), width=(int)%d, height=(int)%d, framerate=(fraction)%d/1 ! "
        "nvvidconv flip-method=%d ! "
        "video/x-raw, width=(int)%d, height=(int)%d, format=(string)BGRx ! "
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
        self.declare_parameter('sensor_id', 0)
        self.declare_parameter('image_size', [960, 540])
        self.declare_parameter('capture_size', [1920, 1080])
        self.declare_parameter('frame_rate', 30)
        self.declare_parameter('flip_method', 0)

        sensor_id = self.get_parameter('sensor_id').value
        display_size = self.get_parameter('image_size').value
        capture_size = self.get_parameter('capture_size').value
        frame_rate = self.get_parameter('frame_rate').value
        flip_method = self.get_parameter('flip_method').value

        # build pipeline
        pipeline = gstreamer_pipeline(
            sensor_id=sensor_id,
            capture_width=capture_size[0],
            capture_height=capture_size[1],
            display_width=display_size[0],
            display_height=display_size[1],
            framerate=frame_rate,
            flip_method=flip_method,
        )

        self.cap = cv2.VideoCapture(gstreamer_pipeline(flip_method=0), cv2.CAP_GSTREAMER)
        if not self.cap.isOpened():
            self.get_logger().error("Unable to open camera")
            raise RuntimeError("Unable to open camera")
        
        self.bridge = CvBridge()
        self.publisher_ = self.create_publisher(Image, 'camera/image_raw', 10)
        
        timer_period = 1.0 / frame_rate #30 hz
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info(f"Camera started with {display_size[0]}x{display_size[1]} @ {frame_rate}fps")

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