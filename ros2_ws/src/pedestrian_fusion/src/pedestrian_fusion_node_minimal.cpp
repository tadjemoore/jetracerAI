#include "pedestrian_fusion/pedestrian_fusion_node.hpp"

using namespace std::chrono_literals;

PedestrianFusionNode::PedestrianFusionNode() : Node("pedestrian_fusion_node")
{
    RCLCPP_INFO(this->get_logger(), "Initializing pedestrian fusion node (Step 1: Basic TensorRT test)...");
    
    // Step 1: Initialize TensorRT pointers to nullptr for safety
    runtime_ = nullptr;
    engine_ = nullptr;
    context_ = nullptr;
    RCLCPP_INFO(this->get_logger(), "TensorRT pointers initialized to nullptr");
    
    // camera intrinsics (example, replace with calibration)
    fx_ = 615.0;
    fy_ = 615.0;
    cx_ = 320.0;
    cy_ = 240.0;

    tf_buffer_=std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_=std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // subscribe to camera images for inference
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/image_raw", 10,
        std::bind(&PedestrianFusionNode::image_callback, this, std::placeholders::_1));

    // detections publisher
    detections_pub_ = this->create_publisher<vision_msgs::msg::Detection2DArray>("/detections", rclcpp::QoS(10));

    RCLCPP_INFO(this->get_logger(), "Subscribed to topics:");
    RCLCPP_INFO(this->get_logger(), "  - /image_raw (camera images)");
    RCLCPP_INFO(this->get_logger(), "Publishing to topics:");
    RCLCPP_INFO(this->get_logger(), "  - /detections (empty detections for testing)");

    RCLCPP_INFO(this->get_logger(), "Minimal pedestrian fusion node started");
}

PedestrianFusionNode::~PedestrianFusionNode()
{
    RCLCPP_INFO(this->get_logger(), "Node shutting down - Step 1 cleanup");
    
    // Step 1: Basic TensorRT cleanup (check for nullptr first)
    if (context_) {
        delete context_;
        context_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up TensorRT context");
    }
    
    if (engine_) {
        delete engine_;
        engine_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up TensorRT engine");
    }
    
    if (runtime_) {
        delete runtime_;
        runtime_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up TensorRT runtime");
    }
}

void PedestrianFusionNode::image_callback(const sensor_msgs::msg::Image::ConstSharedPtr& msg)
{
    RCLCPP_INFO(this->get_logger(), "Received image %dx%d", msg->width, msg->height);
    
    try {
        // Convert ROS image to OpenCV Mat
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        cv::Mat image = cv_ptr->image;
        
        // Run minimal inference (just return empty detections)
        std::vector<vision_msgs::msg::Detection2D> detections;
        if (do_inference(image, detections)) {
            // Publish detections
            vision_msgs::msg::Detection2DArray detection_array;
            detection_array.header = msg->header;
            detection_array.detections = detections;
            detections_pub_->publish(detection_array);
            
            RCLCPP_INFO(this->get_logger(), "Published %zu detections (minimal mode)", detections.size());
        } else {
            RCLCPP_WARN(this->get_logger(), "Inference failed");
        }
    } catch (cv_bridge::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
    }
}

bool PedestrianFusionNode::do_inference(const cv::Mat& image, std::vector<vision_msgs::msg::Detection2D>& detections)
{
    RCLCPP_INFO(this->get_logger(), "Running minimal inference on image %dx%d", image.cols, image.rows);
    
    // Just return empty detections for testing
    detections.clear();
    
    RCLCPP_INFO(this->get_logger(), "Minimal inference completed, found %zu detections", detections.size());
    
    return true;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    
    try {
        RCLCPP_INFO(rclcpp::get_logger("main"), "Creating minimal PedestrianFusionNode...");
        auto node = std::make_shared<PedestrianFusionNode>();
        RCLCPP_INFO(rclcpp::get_logger("main"), "Minimal node created successfully, starting spin...");
        rclcpp::spin(node);
        RCLCPP_INFO(rclcpp::get_logger("main"), "Spin completed, shutting down...");
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Exception in main: %s", e.what());
        rclcpp::shutdown();
        return 1;
    } catch (...) {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Unknown exception in main");
        rclcpp::shutdown();
        return 1;
    }
    
    rclcpp::shutdown();
    return 0;
}
