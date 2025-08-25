#pragma once
#include <vision_msgs/msg/detection2_d.hpp>
#include <geometry_msgs/msg/point.hpp>
#include "pedestrian_fuison/pedestrian_ekf.hpp"
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>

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

class FusionTracker
{
public:
    FusionTracker();

    void setParameters(double association_threshold, double track_timeout, double fx, double fy, double cx, double cy);
    void updateTracks(const std::vector<vision_msgs::msg::Detection2D> &camera_detections,
                     const std::vector<geometry_msgs::msg::Point> &lidar_detections,
                     double current_time);

    const std::vector<FusedDetection> &getTracks() const { return fused_detections_; }
    void clearOldTracks(double current_time);

private:
    void associateDetections(const std::vector<vision_msgs::msg::Detection2D> &camera_detections,
                           const std::vector<geometry_msgs::msg::Point> &lidar_detections,
                           double current_time);

    geometry_msgs::msg::Point transformCameraToBaseLink(const vision_msgs::msg::Detection2D &detection, double estimated_distance);
    geometry_msgs::msg::Point transformLidarToBaseLink(const geometry_msgs::msg::Point &lidar_point);
    double estimateDistanceFromBBox(const vision_msgs::msg::Detection2D &detection);
    double calculateDistance2D(const geometry_msgs::msg::Point &p1, const geometry_msgs::msg::Point &p2);

    std::vector<FusedDetection> fused_detections_;
    double association_threshold_;
    double track_timeout_;
    double next_track_id_;

    double fx_, fy_, cx_, cy_;
};