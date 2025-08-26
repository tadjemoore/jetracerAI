#ifndef PEDESTRIAN_FUSION__SENSOR_FUSION_HPP_
#define PEDESTRIAN_FUSION__SENSOR_FUSION_HPP_

#include <vision_msgs/msg/detection2_d_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/rclcpp.hpp>
#include "pedestrian_fusion/pedestrian_fusion_node.hpp"
#include <vector>
#include <cmath>

class SensorFusion
{
public:
    SensorFusion(double association_threshold = 0.75);

    void update(const std::vector<vision_msgs::msg::Detection2D> &camera_detections,
                const std::vector<geometry_msgs::msg::Point> &lidar_detections,
                const rclcpp::Time &stamp);

    const std::vector<FusedDetection> & get_tracks() const { return fused_detections_; }

private:
    void associate_detections(const std::vector<vision_msgs::msg::Detection2D> &camera_detections,
                              const std::vector<geometry_msgs::msg::Point> &lidar_detections,
                              const rclcpp::Time &stamp);
    
    geometry_msgs::msg::Point transform_camera_to_base_link(const vision_msgs::msg::Detection2D &detection, double estimated_distance);
    geometry_msgs::msg::Point transform_lidar_to_base_link(const geometry_msgs::msg::Point &lidar_point);
    double estimate_distance_from_bbox(const vision_msgs::msg::Detection2D &detection);
    double calculate_distance_2d(const geometry_msgs::msg::Point &p1, const geometry_msgs::msg::Point &p2);

    std::vector<FusedDetection> fused_detections_;
    double association_threshold_;
};

#endif // PEDESTRIAN_FUSION__SENSOR_FUSION_HPP_