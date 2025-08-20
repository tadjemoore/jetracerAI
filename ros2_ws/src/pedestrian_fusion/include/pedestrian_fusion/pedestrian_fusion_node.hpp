#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

// Temporarily comment out problematic includes
// #include <jetson-inference/detectNet.h>
// #include <jetson-utils/cudaMappedMemory.h>
// #include <jetson-utils/cudaRGB.h>
// #include <jetson-utils/loadImage.h>

#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// Temporarily comment out PCL includes
// #include <pcl_conversions/pcl_conversions.h>
// #include <pcl/point_cloud.h>
// #include <pcl/point_types.h>

// #include <laser_geometry/laser_geometry.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <memory>
#include <vector>
#include <eigen3/Eigen/Dense>

// TensorRT includes (Step 1: Basic includes only)
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <fstream>
#include <iostream>

// #include "pedestrian_fusion/coco_classes.hpp"

// Step 1: Add minimal TensorRT logger
class TrtLogger : public nvinfer1::ILogger {
public:
    void log(Severity severity, const char* msg) noexcept override {
        // For testing, just ignore warnings/info to reduce noise
        if (severity <= Severity::kWARNING) {
            std::cout << "[TensorRT] " << msg << std::endl;
        }
    }
};

class PedestrianFusionNode : public rclcpp::Node{
public:
    PedestrianFusionNode();
    ~PedestrianFusionNode();

private:
    void camera_detections_callback(const vision_msgs::msg::Detection2DArray::ConstSharedPtr& detections_msg);
    void lidar_detections_callback(const vision_msgs::msg::Detection2DArray::ConstSharedPtr& detections_msg);
    void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr& msg);
    void fuse_results();
    
    // TensorRT methods (Step 6: Add essential methods)
    bool load_engine(const std::string& engine_path);
    bool do_inference(const cv::Mat& image, std::vector<vision_msgs::msg::Detection2D>& detections);
    void preprocess_image(const cv::Mat& image, float* input_data);
    void postprocess_detections(float* output_data, std::vector<vision_msgs::msg::Detection2D>& detections, int img_width, int img_height);
    void draw_detections(cv::Mat& image, const std::vector<vision_msgs::msg::Detection2D>& detections);

    // camera intrinsics
    double fx_, fy_, cx_, cy_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

        // subcribers (minimal for testing)
    // rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr camera_detections_sub_;
    // rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr lidar_detections_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;

    // publishers (minimal for testing)
    // rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pedestrian_pub_;
    rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr detections_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_image_pub_;

    // detection storage (disabled)
    // std::vector<geometry_msgs::msg::Pose> camera_detections_;
    // std::vector<geometry_msgs::msg::Pose> lidar_detections_;

    // Step 6: Add essential TensorRT variables for inference
    nvinfer1::IRuntime* runtime_;
    nvinfer1::ICudaEngine* engine_;
    nvinfer1::IExecutionContext* context_;
    
    // Basic inference variables
    std::string input_tensor_name_;
    std::string output_tensor_name_;
    
    void* gpu_input_buffer_;
    void* gpu_output_buffer_;
    float* cpu_input_buffer_;
    float* cpu_output_buffer_;
    
    int input_size_;
    int output_size_;
    int input_width_;
    int input_height_;
    
    // Keep inference thresholds simple for now
    float confidence_threshold_;
    float nms_threshold_;
};