#include "pedestrian_fusion/pedestrian_fusion_node.hpp"

using namespace std::chrono_literals;

PedestrianFusionNode::PedestrianFusionNode() : Node("pedestrian_fusion_node")
{
    RCLCPP_INFO(this->get_logger(), "Initializing pedestrian fusion node...");
    
    // Skip TensorRT loading for now
    RCLCPP_WARN(this->get_logger(), "TensorRT disabled - running in minimal mode");
    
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
    RCLCPP_INFO(this->get_logger(), "  - /detections (person detections)");

    RCLCPP_INFO(this->get_logger(), "Pedestrian fusion node started");
}

PedestrianFusionNode::~PedestrianFusionNode()
{
    RCLCPP_INFO(this->get_logger(), "Shutting down pedestrian fusion node");
}

void PedestrianFusionNode::camera_detections_callback(
    const vision_msgs::msg::Detection2DArray::ConstSharedPtr& detections_msg)
{
    RCLCPP_INFO(this->get_logger(), "Received camera detections with %zu detections", detections_msg->detections.size());
    // Temporarily disable fusion functionality
    /*
    camera_detections_.clear();
    for (const auto& detection : detections_msg->detections) {
        geometry_msgs::msg::Pose pose;
        pose.position.x = detection.bbox.center.position.x;
        pose.position.y = detection.bbox.center.position.y;
        pose.position.z = 0.0; // Assuming ground level
        camera_detections_.push_back(pose);
    }
    fuse_results();
    */
}

void PedestrianFusionNode::lidar_detections_callback(
    const vision_msgs::msg::Detection2DArray::ConstSharedPtr& detections_msg)
{
    RCLCPP_INFO(this->get_logger(), "Received lidar detections with %zu detections", detections_msg->detections.size());
    // Completely disable lidar functionality for debugging
    /*
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

    // replace with RPLiDAR A1
    for (const auto& detection : detections_msg->detections) {
        geometry_msgs::msg::Pose pose;
        pose.position.x = detection.bbox.center.position.x;
        pose.position.y = detection.bbox.center.position.y;
        pose.position.z = 0.0; // Assuming ground level
        lidar_detections_.push_back(pose);
    }
    fuse_results();
    */
}

void PedestrianFusionNode::fuse_results()
{
    RCLCPP_INFO(this->get_logger(), "fuse_results called - disabled for debugging");
    // Completely disable fusion for debugging
    /*
    //TODO: add EKF
    geometry_msgs::msg::PoseArray poses;
    poses.header.stamp = this->now();
    poses.header.frame_id = "base_link";

    // placeholder, merge camera, lidar, and people detections
    // poses.poses.insert(poses.poses.end(), camera_detections_.begin(), camera_detections_.end());
    // poses.poses.insert(poses.poses.end(), lidar_detections_.begin(), lidar_detections_.end());

    poses.poses = camera_detections_;

    pedestrian_pub_->publish(poses);
    */
}

void PedestrianFusionNode::image_callback(const sensor_msgs::msg::Image::ConstSharedPtr& msg)
{
    RCLCPP_INFO(this->get_logger(), "Received image %dx%d", msg->width, msg->height);
    
    try {
        // Create empty detection array for testing
        vision_msgs::msg::Detection2DArray detection_array;
        detection_array.header = msg->header;
        // detection_array.detections is empty for now
        
        detections_pub_->publish(detection_array);
        RCLCPP_INFO(this->get_logger(), "Published empty detections array");
        
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Exception in image callback: %s", e.what());
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    
    try {
        RCLCPP_INFO(rclcpp::get_logger("main"), "Creating PedestrianFusionNode...");
        auto node = std::make_shared<PedestrianFusionNode>();
        RCLCPP_INFO(rclcpp::get_logger("main"), "Node created successfully, starting spin...");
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