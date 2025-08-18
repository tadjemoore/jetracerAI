#include "pedestrian_fusion/pedestrian_fusion_node.hpp"

//TODO: replace TODOs with actual implementations \
// and remove placeholder comment

PedestrianFusionNode::PedestrianFusionNode() : Node("pedestrian_fusion_node")
{
    RCLCPP_INFO(this->get_logger(), "Initializing pedestrian fusion node...");
    // camera intrinsics (example, replace with calibration)
    fx_ = 615.0;
    fy_ = 615.0;
    cx_ = 320.0;
    cy_ = 240.0;

    tf_buffer_=std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_=std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // subscribe to camera images (from peoplenet)
    camera_detections_sub_ = this->create_subscription<vision_msgs::msg::Detection2DArray>(
        "/camera/detections", 10,
        std::bind(&PedestrianFusionNode::camera_detections_callback, this, std::placeholders::_1));
    
    // lidar detections
    lidar_detections_sub_ = this->create_subscription<vision_msgs::msg::Detection2DArray>(
        "/lidar/detections", 10,
        std::bind(&PedestrianFusionNode::lidar_detections_callback, this, std::placeholders::_1));
    
        
        // leg_detector people detections
        people_detections_sub_ = this->create_subscription<people_msgs::msg::People>(
            "/people", 10,
            std::bind(&PedestrianFusionNode::people_detections_callback, this, std::placeholders::_1));
            
    // pedestrian publisher
    pedestrian_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/pedestrian_states", 10);

void PedestrianFusionNode::people_detections_callback(const people_msgs::msg::People::ConstSharedPtr& msg)
{
    RCLCPP_INFO(this->get_logger(), "Received people detections with %zu people", msg->people.size());
    people_detections_.clear();
    for (const auto& person : msg->people) {
        geometry_msgs::msg::Pose pose;
        pose.position = person.position;
        people_detections_.push_back(pose);
    }
    fuse_results();
}

    RCLCPP_INFO(this->get_logger(), "Pedestrian fusion node started");
}

void PedestrianFusionNode::camera_detections_callback(
    const vision_msgs::msg::Detection2DArray::ConstSharedPtr& detections_msg)
{
    RCLCPP_INFO(this->get_logger(), "Received camera detections with %zu detections", detections_msg->detections.size());
    camera_detections_.clear();
    for (const auto& detection : detections_msg->detections) {
        geometry_msgs::msg::Pose pose;
        pose.position.x = detection.bbox.center.x;
        pose.position.y = detection.bbox.center.y;
        pose.position.z = 0.0; // Assuming ground level
        camera_detections_.push_back(pose);
    }
    fuse_results();
}

void PedestrianFusionNode::lidar_detections_callback(
    const vision_msgs::msg::Detection2DArray::ConstSharedPtr& detections_msg)
{
    RCLCPP_INFO(this->get_logger(), "Received lidar detections with %zu detections", detections_msg->detections.size());
    // Convert PCL cloud to point pillars input format and run inference
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

    // replace with RPLiDAR A1
    for (const auto& detection : detections_msg->detections) {
        geometry_msgs::msg::Pose pose;
        pose.position.x = detection.bbox.center.x;
        pose.position.y = detection.bbox.center.y;
        pose.position.z = 0.0; // Assuming ground level
        lidar_detections_.push_back(pose);
    }
    fuse_results();
}

void PedestrianFusionNode::people_detections_callback(
    const people_msgs::msg::People::ConstSharedPtr& msg)
{
    RCLCPP_INFO(this->get_logger(), "Received people detections with %zu people", msg->people.size());
    people_detections_.clear();
    for (const auto& person : msg->people) {
        geometry_msgs::msg::Pose pose;
        pose.position = person.position;
        people_detections_.push_back(pose);
    }
    fuse_results();
}

void PedestrianFusionNode::fuse_results()
{
    //TODO: add EKF
    geometry_msgs::msg::PoseArray poses;
    poses.header.stamp = this->now();
    poses.header.frame_id = "base_link";

    // placeholder, merge camera, lidar, and people detections
    poses.poses.insert(poses.poses.end(), camera_detections_.begin(), camera_detections_.end());
    poses.poses.insert(poses.poses.end(), lidar_detections_.begin(), lidar_detections_.end());
    poses.poses.insert(poses.poses.end(), people_detections_.begin(), people_detections_.end());

    pedestrian_pub_->publish(poses);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PedestrianFusionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}