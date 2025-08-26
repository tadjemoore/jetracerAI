#ifndef PEDESTRIAN_FUSION__LIDAR_PROCESSOR_HPP_
#define PEDESTRIAN_FUSION__LIDAR_PROCESSOR_HPP_

#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <vector>
#include <cmath>
#include <limits>
#include <iostream>

class LidarProcessor
{
public:
    LidarProcessor(double eps = 0.25, int min_points = 5,
                   double leg_diameter_min = 0.05,
                   double leg_diameter_max = 0.25)
                   : dbscan_eps_(eps), dbscan_min_points_(min_points),
                     leg_diameter_min_(leg_diameter_min), leg_diameter_max_(leg_diameter_max) {}
    std::vector<geometry_msgs::msg::Point> detectLegs(const sensor_msgs::msg::LaserScan &scan);

private:
    std::vector<geometry_msgs::msg::Point> dbscanClusterPoints(const std::vector<geometry_msgs::msg::Point> &points);
    std::vector<std::vector<int>> dbscan(const std::vector<geometry_msgs::msg::Point> &points, double eps, int min_points);
    std::vector<int> regionQuery(const std::vector<geometry_msgs::msg::Point> &points, int point_idx, double eps);
    bool isLegCluster(const std::vector<geometry_msgs::msg::Point> &cluster);
    geometry_msgs::msg::Point clusterCentroid(const std::vector<geometry_msgs::msg::Point> &cluster);

    double calculateDistance2D(const geometry_msgs::msg::Point &p1, const geometry_msgs::msg::Point &p2);

    double dbscan_eps_;
    int dbscan_min_points_;
    double leg_diameter_min_;
    double leg_diameter_max_;
};

#endif // PEDESTRIAN_FUSION__LIDAR_PROCESSOR_HPP_