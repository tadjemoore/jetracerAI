#pragma once
#include <vision_msgs/msg/detection2_d.hpp>
#include <geometry_msgs/msg/point.hpp>
#include "pedestrian_fusion/pedestrian_ekf.hpp"
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>

struct FusedDetection
{
    geometry_msgs::msg::Pose pose;
    geometry_msgs::msg::Vector3 velocity;
    float confidence;
    int track_id;
    double last_update_time;
    std::unique_ptr<PedestrianEKF> ekf;
};

class FusionTracker
{
public:
    FusionTracker();
    ~FusionTracker() = default;

    void setParameters(double association_threshold, double track_timeout, double fx, double fy, double cx, double cy);
    void updateTracks(const std::vector<vision_msgs::msg::Detection2D> &camera_detections,
                     const std::vector<geometry_msgs::msg::Point> &lidar_detections,
                     double current_time);

    void clearOldTracks(double current_time);
    const std::vector<FusedDetection> &getTracks() const { return tracks_; }
                     
private:
    double association_threshold_;
    double track_timeout_;
    double next_track_id_;
    double fx_, fy_, cx_, cy_;
    int next_track_id_;
    
    std::vector<FusedDetection> tracks_;

    void associateDetections(const std::vector<vision_msgs::msg::Detection2D> &camera_detections,
                           const std::vector<geometry_msgs::msg::Point> &lidar_detections,
                           double current_time);

    geometry_msgs::msg::Point transformCameraToBaseLink(const vision_msgs::msg::Detection2D &detection, double estimated_distance);
    geometry_msgs::msg::Point transformLidarToBaseLink(const geometry_msgs::msg::Point &lidar_point);
    double estimateDistanceFromBBox(const vision_msgs::msg::Detection2D &detection);
    double calculateDistance2D(const geometry_msgs::msg::Point &p1, const geometry_msgs::msg::Point &p2);
};