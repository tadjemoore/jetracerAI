#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <meessage_filters/subscriber.h>
#include <messgae_filters/time_synchronizer.h>
#include <cv_bridge/cv_bridge.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <opencv2/opencv.hpp>
#include <memory>
#include <vector>

class PedestrianFusionNode : public rclcpp::Node{
public:
    PedestrianFusionNode();

private:
    void callback(
        const sensor_msgs::msg::Image::ConstSharedPtr &image_msg,
        const sensor_msgs::msg::PointCloud2::ConstShareptr &lidar_msg);

    void run_camera_inference(const cv::Mat &img);
    void run_lidar_inferenct(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud);
    void fuse_results();

    message_filters::Subscriber<sensor_msgs::msg::Image> image_sub_;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> lidar_sub_;
    std::shared_ptr<message_filters::TimeSychronizer<sensor_msgs::msg::Image, sensor_msgs::msg::PointCloud2>> sync_;

    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pedestrian_pub_;

    // placeholder detection storage
    std::vector<geometry_msgs::msg::Pose> camera_detections_;
    std::vector<geometry_msgs::msg::Pose> lidar_detections_;

    //TODO: TensorRT engine handles / context
};