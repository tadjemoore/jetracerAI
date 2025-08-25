#include "pedestrian_fusion/camera_detector.hpp"
#include <iostream>
#include <fstream>
#include <cuda_runtime.h>

// Create a simple TensorRT logger
class TrtLogger : public nvinfer1::ILogger
{
public:
    void log(Severity severity, const char* msg) noexcept override
    {
        if (severity <= Severity::kWARNING)
        {
            std::cout << "[TensorRT] " << msg << std::endl;
        }
    }
};

CameraDetector::CameraDetector()
    : runtime_(nullptr), engine_(nullptr), context_(nullptr),
      gpu_input_buffer_(nullptr), gpu_output_buffer_(nullptr),
      cpu_input_buffer_(nullptr), cpu_output_buffer_(nullptr),
      input_size_(0), output_size_(0), input_width_(640), input_height_(640),
      confidence_threshold_(0.3f), nms_threshold_(0.4f)
{
}

CameraDetector::~CameraDetector()
{
    // Cleanup GPU memory
    if (gpu_input_buffer_) {
        cudaFree(gpu_input_buffer_);
        std::cout << "[CameraDetector] Cleaned up GPU input buffer" << std::endl;
    }
    if (gpu_output_buffer_) {
        cudaFree(gpu_output_buffer_);
        std::cout << "[CameraDetector] Cleaned up GPU output buffer" << std::endl;
    }
    
    // Cleanup CPU memory
    if (cpu_input_buffer_) {
        delete[] cpu_input_buffer_;
    }
    if (cpu_output_buffer_) {
        delete[] cpu_output_buffer_;
    }
    
    // Cleanup TensorRT objects
    if (context_) {
        delete context_;
        std::cout << "[CameraDetector] Cleaned up TensorRT context" << std::endl;
    }
    if (engine_) {
        delete engine_;
        std::cout << "[CameraDetector] Cleaned up TensorRT engine" << std::endl;
    }
    if (runtime_) {
        delete runtime_;
        std::cout << "[CameraDetector] Cleaned up TensorRT runtime" << std::endl;
    }
}

bool CameraDetector::initialize(const std::string& engine_path)
{
    return loadEngine(engine_path);
}

void CameraDetector::setThresholds(float confidence, float nms)
{
    confidence_threshold_ = confidence;
    nms_threshold_ = nms;
}

bool CameraDetector::loadEngine(const std::string& engine_path)
{
    try {
        static TrtLogger trt_logger;
        
        runtime_ = nvinfer1::createInferRuntime(trt_logger);
        if (!runtime_) {
            std::cerr << "[CameraDetector] Failed to create TensorRT runtime" << std::endl;
            return false;
        }

        // Read engine file
        std::ifstream engine_file(engine_path, std::ios::binary);
        if (!engine_file) {
            std::cerr << "[CameraDetector] Cannot read engine file: " << engine_path << std::endl;
            return false;
        }

        engine_file.seekg(0, std::ios::end);
        size_t size = engine_file.tellg();
        engine_file.seekg(0, std::ios::beg);

        std::vector<char> engine_data(size);
        engine_file.read(engine_data.data(), size);
        engine_file.close();

        // Deserialize engine
        engine_ = runtime_->deserializeCudaEngine(engine_data.data(), size);
        if (!engine_) {
            std::cerr << "[CameraDetector] Failed to deserialize CUDA engine" << std::endl;
            return false;
        }

        // Create execution context
        context_ = engine_->createExecutionContext();
        if (!context_) {
            std::cerr << "[CameraDetector] Failed to create execution context" << std::endl;
            return false;
        }

        // Get tensor info
        int32_t num_io_tensors = engine_->getNbIOTensors();
        std::cout << "[CameraDetector] Number of IO tensors: " << num_io_tensors << std::endl;
        
        if (num_io_tensors < 2) {
            std::cerr << "[CameraDetector] Engine doesn't have enough IO tensors (expected 2, got " 
                      << num_io_tensors << ")" << std::endl;
            return false;
        }

        input_tensor_name_ = engine_->getIOTensorName(0);
        output_tensor_name_ = engine_->getIOTensorName(1);

        // Get input dimensions
        nvinfer1::Dims input_dims = engine_->getTensorShape(input_tensor_name_.c_str());
        std::cout << "[CameraDetector] Input tensor: " << input_tensor_name_ 
                  << " with " << input_dims.nbDims << " dimensions:" << std::endl;
        
        for (int i = 0; i < input_dims.nbDims; ++i) {
            std::cout << "  Input dim[" << i << "] = " << input_dims.d[i] << std::endl;
        }

        // Set input dimensions based on tensor info
        if (input_dims.nbDims >= 3) {
            input_height_ = input_dims.d[input_dims.nbDims - 2];
            input_width_ = input_dims.d[input_dims.nbDims - 1];
        }

        std::cout << "[CameraDetector] Using input size: " << input_width_ << "x" << input_height_ << std::endl;

        // Calculate buffer sizes
        input_size_ = 3 * input_width_ * input_height_;  // RGB channels
        
        nvinfer1::Dims output_dims = engine_->getTensorShape(output_tensor_name_.c_str());
        output_size_ = 1;
        for (int i = 0; i < output_dims.nbDims; ++i) {
            output_size_ *= output_dims.d[i];
        }

        std::cout << "[CameraDetector] Input size: " << input_size_ 
                  << ", Output size: " << output_size_ << std::endl;

        // Allocate GPU memory
        cudaError_t cuda_status = cudaMalloc(&gpu_input_buffer_, input_size_ * sizeof(float));
        if (cuda_status != cudaSuccess) {
            std::cerr << "[CameraDetector] Failed to allocate GPU input buffer: " 
                      << cudaGetErrorString(cuda_status) << std::endl;
            return false;
        }

        cuda_status = cudaMalloc(&gpu_output_buffer_, output_size_ * sizeof(float));
        if (cuda_status != cudaSuccess) {
            std::cerr << "[CameraDetector] Failed to allocate GPU output buffer: " 
                      << cudaGetErrorString(cuda_status) << std::endl;
            return false;
        }

        // Allocate CPU memory
        cpu_input_buffer_ = new float[input_size_];
        cpu_output_buffer_ = new float[output_size_];

        std::cout << "[CameraDetector] TensorRT engine loaded successfully!" << std::endl;
        return true;

    } catch (const std::exception& e) {
        std::cerr << "[CameraDetector] Exception in loadEngine: " << e.what() << std::endl;
        return false;
    }
}

bool CameraDetector::detect(const cv::Mat& image, std::vector<vision_msgs::msg::Detection2D>& detections)
{
    detections.clear();
    
    if (!context_ || !cpu_input_buffer_ || !cpu_output_buffer_) {
        std::cout << "[CameraDetector] TensorRT not initialized, skipping detection" << std::endl;
        return true; // Return true to continue without crashing
    }
    
    try {
        // Preprocess image
        preprocessImage(image, cpu_input_buffer_);
        
        // Copy to GPU
        cudaError_t cuda_status = cudaMemcpy(gpu_input_buffer_, cpu_input_buffer_, 
                                           input_size_ * sizeof(float), cudaMemcpyHostToDevice);
        if (cuda_status != cudaSuccess) {
            std::cerr << "[CameraDetector] Failed to copy input to GPU: " 
                      << cudaGetErrorString(cuda_status) << std::endl;
            return false;
        }
        
        // Set tensor addresses
        if (!context_->setTensorAddress(input_tensor_name_.c_str(), gpu_input_buffer_) ||
            !context_->setTensorAddress(output_tensor_name_.c_str(), gpu_output_buffer_)) {
            std::cerr << "[CameraDetector] Failed to set tensor addresses" << std::endl;
            return false;
        }
        
        // Execute inference
        bool status = context_->executeV2(nullptr);
        if (!status) {
            std::cerr << "[CameraDetector] Failed to execute inference" << std::endl;
            return false;
        }
        
        // Copy results back
        cuda_status = cudaMemcpy(cpu_output_buffer_, gpu_output_buffer_, 
                               output_size_ * sizeof(float), cudaMemcpyDeviceToHost);
        if (cuda_status != cudaSuccess) {
            std::cerr << "[CameraDetector] Failed to copy output from GPU: " 
                      << cudaGetErrorString(cuda_status) << std::endl;
            return false;
        }
        
        // Postprocess
        postprocessDetections(cpu_output_buffer_, detections, image.cols, image.rows);
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "[CameraDetector] Exception in detect: " << e.what() << std::endl;
        return false;
    }
}

void CameraDetector::preprocessImage(const cv::Mat& image, float* input_data)
{
    // Resize image to input size
    cv::Mat resized_image;
    cv::resize(image, resized_image, cv::Size(input_width_, input_height_));
    
    // Convert BGR to RGB and normalize
    cv::Mat rgb_image;
    cv::cvtColor(resized_image, rgb_image, cv::COLOR_BGR2RGB);
    rgb_image.convertTo(rgb_image, CV_32F, 1.0 / 255.0);
    
    // Convert to CHW format (channels first)
    std::vector<cv::Mat> channels(3);
    cv::split(rgb_image, channels);
    
    for (int c = 0; c < 3; ++c) {
        std::memcpy(input_data + c * input_width_ * input_height_,
                    channels[c].data, input_width_ * input_height_ * sizeof(float));
    }
}

void CameraDetector::postprocessDetections(float* output_data, 
                                         std::vector<vision_msgs::msg::Detection2D>& detections, 
                                         int img_width, int img_height)
{
    // This is a simplified postprocessing - adjust based on your YOLO model output format
    detections.clear();
    
    // YOLO output typically has format: [batch, num_detections, 85] for COCO
    // where 85 = 4 (bbox) + 1 (confidence) + 80 (classes)
    
    const int num_classes = 80;  // COCO dataset
    const int bbox_elements = 4;
    const int confidence_elements = 1;
    const int total_elements = bbox_elements + confidence_elements + num_classes;
    
    // Simplified example - you may need to adjust based on your model's output format
    std::cout << "[CameraDetector] Postprocessing complete - simplified version" << std::endl;
}