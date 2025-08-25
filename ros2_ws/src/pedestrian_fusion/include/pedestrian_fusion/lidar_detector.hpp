#pragma once
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <algorithm>

class LidarDetector
{
public:
    LidarDetector();
    ~LidarDetector() = default;

    void setParameters(double eps, int min_points, double leg_min, double leg_max);
    std::vector<geometry_msgs::msg::Point> detectLegs(const sensor_msgs::msg::LaserScan::ConstSharedPtr &scan);

private:
    std::vector<geometry_msgs::msg::Point> dbscanCluster(const std::vector<geometry_msgs::msg::Point> &points);
    std::vector<std::vector<int>> dbscan(const std::vector<geometry_msgs::msg::Point> &points, double eps, int min_points);
    std::vector<int> regionQuery(const std::vector<geometry_msgs::msg::Point> &points, int point_idx, double eps);
    bool isLegCluster(const std::vector<geometry_msgs::msg::Point> &cluster);
    geometry_msgs::msg::Point clusterCentroid(const std::vector<geometry_msgs::msg::Point> &cluster);
    double calculateDistance(const geometry_msgs::msg::Point& p1, const geometry_msgs::msg::Point& p2);

    double dbscan_eps_;     // Maximum distance between points in a cluster
    int dbscan_min_points_; // Minimum points required to form a cluster
    double leg_diameter_min_;      // Minimum leg cluster diameter (meters)
    double leg_diameter_max_;      // Maximum leg cluster diameter (meters)
    double leg_separation_max_;    // Maximum distance between legs (meters)
};