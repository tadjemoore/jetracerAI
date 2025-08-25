#pragma once
#include <opencv2/opencv.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <rclcpp/rclcpp.hpp>
#include "pedestrian_fusion/tracking/fusion_tracker.hpp"

class Visualizer
{
public:
    Visualizer();

    void setParameters(double fx, double fy, double cx, double cy);
    void drawDetections(cv::Mat &image, const std::vector<vision_msgs::msg::Detection2D> &detections);
    void drawFusedDetections(cv::Mat &image, const std::vector<FusedDetection> &tracks);

private:
    cv::Point2f projectToImage(const geometry_msgs::msg::Point& world_point);

    double fx_, fy_, cx_, cy_,
};