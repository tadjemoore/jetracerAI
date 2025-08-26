#ifndef PEDESTRIAN_FUSION__SENSOR_FUSION_HPP_
#define PEDESTRIAN_FUSION__SENSOR_FUSION_HPP_

#include <vision_msgs/msg/detection2_d_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/rclcpp.hpp>
#include "pedestrian_fusion/fused_detection.hpp"
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.h>
#include <vector>
#include <cmath>

class SensorFusion
{
public:
    SensorFusion(tf2_ros::Buffer &tf_buffer, double association_threshold,
                 double fx, double fy, double cx, double cy);

    void update(const std::vector<vision_msgs::msg::Detection2D> &camera_detections,
                const std::vector<geometry_msgs::msg::Point> &lidar_detections,
                const rclcpp::Time &stamp);

    const std::vector<FusedDetection> & get_tracks() const { return fused_detections_; }

private:
    tf2_ros::Buffer &tf_buffer_;

    void associateDetections(const std::vector<vision_msgs::msg::Detection2D> &camera_detections,
                              const std::vector<geometry_msgs::msg::Point> &lidar_detections,
                              const rclcpp::Time &stamp);
    
    geometry_msgs::msg::Point transformCameraToBaseLink(const vision_msgs::msg::Detection2D &detection, double estimated_distance, const rclcpp::Time &stamp);
    geometry_msgs::msg::Point transformLidarToBaseLink(const geometry_msgs::msg::Point &lidar_point, const rclcpp::Time &stamp);
    double estimateDistanceFromBbox(const vision_msgs::msg::Detection2D &detection);
    double calculateDistance2D(const geometry_msgs::msg::Point &p1, const geometry_msgs::msg::Point &p2);

    int next_track_id_ = 0;
    double track_timeout_ = 1.5; // seconds

    double fx_, fy_, cx_, cy_; // Camera intrinsics (to be set externally)

    std::vector<FusedDetection> fused_detections_;
    double association_threshold_;
};

#endif // PEDESTRIAN_FUSION__SENSOR_FUSION_HPP_