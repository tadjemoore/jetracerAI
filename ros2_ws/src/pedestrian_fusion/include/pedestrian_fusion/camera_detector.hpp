#pragma once
#include <opencv2/opencv.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <NvInfer.h>
#include <rclcpp/rclcpp.hpp>
#include <fstream>
#include <cuda_runtime.h>

class CameraDetector
{
public:
    CameraDetector();
    ~CameraDetector();

    bool initialize(const std::string& engine_path);
    bool detect(const cv::Mat& image, std::vector<vision_msgs::msg::Detection2D>& detections);

    void setThresholds(float confidence, float nms);

private:
    bool loadEngine(const std::string &engine_path);
    void preprocessImage(const cv::Mat &image, float *input_data);
    void postprocessDetections(float *output_data, std::vector<vision_msgs::msg::Detection2D> &detections, int img_width, int img_height);

    // TensorRT variables
    nvinfer1::IRuntime *runtime_;
    nvinfer1::ICudaEngine *engine_;
    nvinfer1::IExecutionContext *context_;

    std::string input_tensor_name_;
    std::string output_tensor_name_;

    void *gpu_input_buffer_;
    void *gpu_output_buffer_;
    float *cpu_input_buffer_;
    float *cpu_output_buffer_;

    int input_size_;
    int output_size_;
    int input_width_;
    int input_height_;

    float confidence_threshold_;
    float nms_threshold_;
};