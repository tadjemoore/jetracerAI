#include "pedestrian_fusion_node.hpp"
#include <opencv2/opencv.hpp>

PedestrianFusionNode::PedestrianFusionNode() : Node("pedestrian_fusion_node")
{
    image_sub_.subscribe(this, "/camera/image_raw");
    lidar_sub_.subscribe(this, "/points");

    sync_ = std::make_shared<message_filters::TimeSycnchronizer<sensor_msgs::msg::Image, sensor_msgs::msg::PointCloud2>>(image_sub_, lidar_sub_, 10);
    sync_->registerCallback(std::bind(&PedestrianFusionNode::callbac, this, std::placeholders::_1, std::placeholders::_2));

    pedestrian_sub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/pedestrian_states", 10);

    RCLCPP_INFO(this->get_logger(), "Pedestrian fusion node started");
}

void PedestrianFusionNode::callback(
    const sensor_msgs::msg::Image::ConstSharedPtr& image_msg,
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& lidar_msg)
    {
        cv::Mat imag = cv_bridge::toCvCopy(image_msg, "bgr8")->image;
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(*lidar_msg, *cloud);

        run_camera_inference(img);
        run_lidar_inference(cloud);
        fuse_results();
    }

void PedestrianFusionNode::run_camera_inference(const cv::Mat &img)
{
    //TODO: load engine and run inference
}

void PedestrianFusionNode::run_lidar_inference(const pcl::PointCloud < pcl::PointXYZ>::Ptr &cloud)
{
    //TODO: load point pillars engine and inferenct
}

void PedestrianFusionNode::fuse_results()
{
    //TODO: add EKF
    geometry_msgs::msg::PoseArray poses;
    poses.header.stamp = this->now();
    poses.header.frame_id = "base_link";

    pedestrian_pub_->publish(poses);
}
