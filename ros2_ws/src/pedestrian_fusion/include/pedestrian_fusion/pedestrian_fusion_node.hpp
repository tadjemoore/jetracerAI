#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_array.hpp>

#include <jetson-inference/detectNet.h>
#include <jetson-utils/cudaMappedMemory.h>
#include <jetson-utils/cudaRGB.h>
#include <jetson-utils/loadImage.h>

#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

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
    void callback(
        const sensor_msgs::msg::Image::ConstSharedPtr &rdl_msg,
        const sensor_msgs::msg::PointCloud2::ConstSharedPtr &lidar_msg);

    void run_lidar_inference(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud);
    void fuse_results();

    // camera intrinsics
    double fx_, fy_, cx_, cy_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;


    message_filters::Subscriber<ros_deep_learning::msg::Detections> rdl_sub_;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> pc_sub_;

    // Synchronizer for the RDL and Lidar messages
    typedef message_filters::sync_policies::ApproximateTime<
        ros_deep_learning::msg::Detections,
        sensor_msgs::msg::PointCloud2> SyncPolicy;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
    
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pedestrian_pub_;

    // placeholder detection storage
    std::vector<geometry_msgs::msg::Pose> camera_detections_;
    std::vector<geometry_msgs::msg::Pose> lidar_detections_;

    // TensorRT related members, init in constructor
    void* trt_engine_; // Placeholder for TensorRT engine
    void* trt_context_; // Placeholder for TensorRT context
    void *trt_runtime_; // Placeholder for TensorRT runtime

    //TODO: TensorRT engine handles / context
};