#ifndef PEDESTRIAN_FUSION__TRT_INFERENCE_HPP_
#define PEDESTRIAN_FUSION__TRT_INFERENCE_HPP_

#include <vision_msgs/msg/detection2_d_array.hpp>
#include <opencv2/opencv.hpp>
#include <cuda_runtime_api.h>
#include <NvInfer.h>
#include <fstream>
#include <iostream>
#include <vector>
#include <string>

namespace nvinfer1
{
    class IRuntime;
    class ICudaEngine;
    class IExecutionContext;
}

class TrtLogger : public nvinfer1::ILogger
{
public:
    void log(Severity severity, const char *msg) noexcept override
    {
        // For testing, just ignore warnings/info to reduce noise
        if (severity <= Severity::kWARNING)
        {
            std::cout << "[TensorRT] " << msg << std::endl;
        }
    }
};

class TrtInference{
public:
    explicit TrtInference(const std::string &engine_path);
    ~TrtInference();

    bool is_initialized() const { return initialized_; }

    std::vector<vision_msgs::msg::Detection2D> infer(const cv::Mat &image);

private:
    bool load_engine(const std::string &engine_path);
    bool do_inference(const cv::Mat &image, std::vector<vision_msgs::msg::Detection2D> &detections);
    void preprocess_image(const cv::Mat &image, float *input_data);
    void postprocess_detections(float *output_data, std::vector<vision_msgs::msg::Detection2D> &detections, int img_width, int img_height);

    // TensorRT components
    nvinfer1::IRuntime *runtime_;
    nvinfer1::ICudaEngine *engine_;
    nvinfer1::IExecutionContext *context_;

    // Basic inference variables
    
    void *gpu_input_buffer_;
    void *gpu_output_buffer_;
    float *cpu_input_buffer_;
    float *cpu_output_buffer_;
    
    int input_size_;
    int output_size_;
    int input_width_;
    int input_height_;
    
    std::string input_tensor_name_;
    std::string output_tensor_name_;

    // Keep inference thresholds simple for now
    float confidence_threshold_;
    float nms_threshold_;

    bool initialized_;
};

#endif // PEDESTRIAN_FUSION__TRT_INFERENCE_HPP_