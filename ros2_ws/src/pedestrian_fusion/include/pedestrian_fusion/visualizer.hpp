#ifndef PEDESTRIAN_FUSION__VISUALIZER_HPP_
#define PEDESTRIAN_FUSION__VISUALIZER_HPP_

#include <opencv2/opencv.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <memory>
#include <vector>
#include "pedestrian_fusion/fused_detection.hpp"
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

class Visualizer
{
public:
    Visualizer(int img_width, int img_height, tf2_ros::Buffer &tf_buffer, rclcpp::Clock::SharedPtr clock);

    cv::Mat render(const cv::Mat& image,
                   const std::vector<vision_msgs::msg::Detection2D> &camera_detections,
                   const std::vector<geometry_msgs::msg::Point> &lidar_detections,
                   const std::vector<FusedDetection> &fused_detections);
private:
    void drawDetections(cv::Mat &image, const std::vector<vision_msgs::msg::Detection2D> &detections, const std::vector<FusedDetection> &fused_detections);
    void drawTrajectoryArrows(cv::Mat &image, const std::vector<FusedDetection> &fused_detections);
    cv::Point2f projectToImage(const geometry_msgs::msg::Point &world_point);
    int img_width_;
    tf2_ros::Buffer &tf_buffer_;
    int img_height_;
    rclcpp::Clock::SharedPtr clock_;

    double fx_, fy_, cx_, cy_; // Camera intrinsics
};

#endif // PEDESTRIAN_FUSION__VISUALIZER_HPP_
