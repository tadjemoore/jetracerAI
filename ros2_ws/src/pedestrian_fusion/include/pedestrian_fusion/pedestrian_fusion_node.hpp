#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include <jetson-inference/detectNet.h>
#include <jetson-utils/cudaMappedMemory.h>
#include <jetson-utils/cudaRGB.h>
#include <jetson-utils/loadImage.h>

#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <laser_geometry/laser_geometry.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <memory>
#include <vector>
#include <eigen3/Eigen/Dense>

class PedestrianFusionNode : public rclcpp::Node{
public:
    PedestrianFusionNode();

private:
    void camera_detections_callback(const vision_msgs::msg::Detection2DArray::ConstSharedPtr& detections_msg);
    void lidar_detections_callback(const vision_msgs::msg::Detection2DArray::ConstSharedPtr& detections_msg);
    void fuse_results();

    // camera intrinsics
    double fx_, fy_, cx_, cy_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // subcribers
    rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr camera_detections_sub_;
    rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr lidar_detections_sub_;

    // publishers
    rclcpp::Publisher<geometry_msgs::msgs::PoseArray>::SharedPtr pedestrian_pub_;

    // detection storage
    std::vector<vision_msgs::msg::Detection2D> camera_detections_;
    std::vector<vision_msgs::msg::Detection2D> lidar_detections_;

};