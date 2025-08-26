#ifndef PEDESTRIAN_FUSION__FUSED_DETECTION_HPP_
#define PEDESTRIAN_FUSION__FUSED_DETECTION_HPP_

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/rclcpp.hpp>
#include "pedestrian_fusion/pedestrian_ekf.hpp"

// Fused detection structure
struct FusedDetection
{
    geometry_msgs::msg::Pose pose;
    geometry_msgs::msg::Vector3 velocity;
    float confidence;
    bool has_camera_detection;
    bool has_lidar_detection;
    rclcpp::Time timestamp;
    std::vector<geometry_msgs::msg::Pose> trajectory;

    // Add EKF for state estimation
    PedestrianEKF ekf;
    int track_id;
    double last_update_time;
    bool ekf_initialized;

    FusedDetection() : last_update_time(0.0), ekf_initialized(false) {} // Fixed initialization order
};

#endif // PEDESTRIAN_FUSION__FUSED_DETECTION_HPP_