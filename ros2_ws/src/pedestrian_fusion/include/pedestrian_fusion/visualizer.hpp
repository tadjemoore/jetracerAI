#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <opencv2/opencv.hpp>
#include <vector>
#include <iostream>

struct FusedDetection;

class Visualizer
{
public:
    Visualizer();
    ~Visualizer() = default;

    void setParameters(double fx, double fy, double cx, double cy);
    void drawDetections(cv::Mat &image, const std::vector<vision_msgs::msg::Detection2D> &detections);
    void drawTrajectoryArrows(cv::Mat &image, const std::vector<FusedDetection> &tracks);

private:
    double fx_, fy_, cx_, cy_;
    cv::Point2f projectToImage(const geometry_msgs::msg::Point& world_point);
};