#include "pedestrian_fusion/trt_inference.hpp"

TrtInference::TrtInference(const std::string &engine_path)
    : runtime_(nullptr), engine_(nullptr), context_(nullptr),
      gpu_input_buffer_(nullptr), gpu_output_buffer_(nullptr),
      cpu_input_buffer_(nullptr), cpu_output_buffer_(nullptr),
      input_size_(0), output_size_(0),
      input_width_(640), input_height_(640),
      confidence_threshold_(0.3f), nms_threshold_(0.4f),
      initialized_(false)
{
    initialized_ = loadEngine(engine_path);
    if (initialized_)
    {
        std::cout << "TensorRT engine loaded successfully from: " << engine_path << std::endl;
    }
    else
    {
        std::cerr << "Failed to load TensorRT engine from: " << engine_path << std::endl;
    }
}

TrtInference::~TrtInference()
{
    if (cpu_input_buffer_)
    {
        delete[] cpu_input_buffer_;
        cpu_input_buffer_ = nullptr;
        std::cout << "Cleaned up CPU input buffer" << std::endl;
    }

    if (cpu_output_buffer_)
    {
        delete[] cpu_output_buffer_;
        cpu_output_buffer_ = nullptr;
        std::cout << "Cleaned up CPU output buffer" << std::endl;
    }

    if (gpu_input_buffer_)
    {
        cudaFree(gpu_input_buffer_);
        gpu_input_buffer_ = nullptr;
        std::cout << "Cleaned up GPU input buffer" << std::endl;
    }

    if (gpu_output_buffer_)
    {
        cudaFree(gpu_output_buffer_);
        gpu_output_buffer_ = nullptr;
        std::cout << "Cleaned up GPU output buffer" << std::endl;
    }

    // Clean up TensorRT objects
    if (context_)
    {
        delete context_;
        context_ = nullptr;
        std::cout << "Cleaned up TensorRT context" << std::endl;
    }

    if (engine_)
    {
        delete engine_;
        engine_ = nullptr;
        std::cout << "Cleaned up TensorRT engine" << std::endl;
    }

    if (runtime_)
    {
        delete runtime_;
        runtime_ = nullptr;
        std::cout << "Cleaned up TensorRT runtime" << std::endl;
    }
}

bool TrtInference::loadEngine(const std::string &engine_path)
{
    try
    {
        TrtLogger trt_logger;

        // Create TensorRT runtime
        runtime_ = nvinfer1::createInferRuntime(trt_logger);
        if (!runtime_)
        {
            std::cerr << "Failed to create TensorRT runtime" << std::endl;
            return false;
        }

        // Read engine file
        std::ifstream file(engine_path, std::ios::binary);
        if (!file.good())
        {
            std::cerr << "Cannot read engine file: " << engine_path << std::endl;
            return false;
        }

        file.seekg(0, std::ios::end);
        size_t size = file.tellg();
        file.seekg(0, std::ios::beg);

        std::vector<char> engine_data(size);
        file.read(engine_data.data(), size);
        file.close();

        // Deserialize engine
        engine_ = runtime_->deserializeCudaEngine(engine_data.data(), size);
        if (!engine_)
        {
            std::cerr << "Failed to deserialize CUDA engine" << std::endl;
            return false;
        }

        // Create execution context
        context_ = engine_->createExecutionContext();
        if (!context_)
        {
            std::cerr << "Failed to create execution context" << std::endl;
            return false;
        }

        // Get tensor information (but don't allocate memory yet)
        int num_io_tensors = engine_->getNbIOTensors();

        if (num_io_tensors < 2)
        {
            std::cerr << "Engine doesn't have enough IO tensors (expected 2, got " << num_io_tensors << ")" << std::endl;
            return false;
        }

        input_tensor_name_ = engine_->getIOTensorName(0);
        output_tensor_name_ = engine_->getIOTensorName(1);

        // Get tensor dimensions and log them in detail
        nvinfer1::Dims input_dims = engine_->getTensorShape(input_tensor_name_.c_str());
        nvinfer1::Dims output_dims = engine_->getTensorShape(output_tensor_name_.c_str());

        for (int i = 0; i < input_dims.nbDims; ++i)
        {
            std::cout << "  Input dim[" << i << "] = " << input_dims.d[i] << std::endl;
        }

        for (int i = 0; i < output_dims.nbDims; ++i)
        {
            std::cout << "  Output dim[" << i << "] = " << output_dims.d[i] << std::endl;
        }

        // Verify expected input format [1, 3, 640, 640]
        if (input_dims.nbDims == 4 && input_dims.d[0] == 1 && input_dims.d[1] == 3)
        {
            input_width_ = input_dims.d[3];
            input_height_ = input_dims.d[2];
            std::cout << "Engine expects input size: " << input_width_ << "x" << input_height_ << std::endl;
        }
        else
        {
            std::cerr << "Unexpected input tensor format!" << std::endl;
        }

        // Calculate tensor sizes
        input_size_ = 1;
        for (int i = 0; i < input_dims.nbDims; ++i)
        {
            input_size_ *= input_dims.d[i];
        }

        output_size_ = 1;
        for (int i = 0; i < output_dims.nbDims; ++i)
        {
            output_size_ *= output_dims.d[i];
        }

        // Step 7: Allocate GPU and CPU memory
        cudaError_t cuda_status;

        cuda_status = cudaMalloc(&gpu_input_buffer_, input_size_ * sizeof(float));
        if (cuda_status != cudaSuccess)
        {
            std::cerr << "Failed to allocate GPU input buffer: " << cudaGetErrorString(cuda_status) << std::endl;
            return false;
        }

        cuda_status = cudaMalloc(&gpu_output_buffer_, output_size_ * sizeof(float));
        if (cuda_status != cudaSuccess)
        {
            std::cerr << "Failed to allocate GPU output buffer: " << cudaGetErrorString(cuda_status) << std::endl;
            cudaFree(gpu_input_buffer_);
            return false;
        }

        // Allocate CPU memory
        try
        {
            cpu_input_buffer_ = new float[input_size_];
            cpu_output_buffer_ = new float[output_size_];
        }
        catch (const std::bad_alloc &e)
        {
            std::cerr << "Failed to allocate CPU buffers: " << e.what() << std::endl;
            cudaFree(gpu_input_buffer_);
            cudaFree(gpu_output_buffer_);
            return false;
        }


        return true;
    }
    catch (const std::exception &e)
    {
        std::cerr << "Exception in loadEngine: " << e.what() << std::endl;
        return false;
    }
    catch (...)
    {
        std::cerr << "Unknown exception in loadEngine" << std::endl;
        return false;
    }
}

bool TrtInference::doInference(const cv::Mat&image, std::vector<vision_msgs::msg::Detection2D> &detections)
{
    detections = infer(image);
    return !detections.empty();
}

std::vector<vision_msgs::msg::Detection2D> TrtInference::infer(const cv::Mat &image)
{
    std::vector<vision_msgs::msg::Detection2D> detections;

    if(!context_ || !cpu_input_buffer_ || !cpu_output_buffer_) {
        std::cerr << "[TRTInference] TRT inference not properly initialized, skipping inference" << std::endl;
        return detections;
    }
    try
    {
        // Step 8a: Preprocess image
        preprocessImage(image, cpu_input_buffer_);

        // Step 8b: Copy input data to GPU
        cudaError_t cuda_status = cudaMemcpy(gpu_input_buffer_, cpu_input_buffer_, input_size_ * sizeof(float), cudaMemcpyHostToDevice);
        if (cuda_status != cudaSuccess)
        {
            std::cerr << "[TRTInference] Failed to copy input data to GPU: " << cudaGetErrorString(cuda_status) << std::endl;
            return detections;
        }

        // Step 8c: Set tensor addresses for TensorRT 10
        if (!context_->setTensorAddress(input_tensor_name_.c_str(), gpu_input_buffer_))
        {
            std::cerr << "[TRTInference] Failed to set input tensor address" << std::endl;
            return detections;
        }

        if (!context_->setTensorAddress(output_tensor_name_.c_str(), gpu_output_buffer_))
        {
            std::cerr << "[TRTInference] Failed to set output tensor address" << std::endl;
            return detections;
        }

        // Step 8d: Check for dynamic shapes and set them if needed
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Checking for dynamic shapes...");
        nvinfer1::Dims input_dims = engine_->getTensorShape(input_tensor_name_.c_str());
        bool has_dynamic_shapes = false;
        for (int i = 0; i < input_dims.nbDims; ++i)
        {
            if (input_dims.d[i] == -1)
            {
                has_dynamic_shapes = true;
                std::cerr << "[TRTInference] Dynamic shape detected at dimension " << i << std::endl;
            }
        }

        if (has_dynamic_shapes)
        {
            // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Setting input shape for dynamic engine...");
            //  Set static shape [1, 3, 640, 640] for dynamic batch size
            nvinfer1::Dims static_dims;
            static_dims.nbDims = 4;
            static_dims.d[0] = 1;   // batch size
            static_dims.d[1] = 3;   // channels
            static_dims.d[2] = 640; // height
            static_dims.d[3] = 640; // width

            if (!context_->setInputShape(input_tensor_name_.c_str(), static_dims))
            {
                std::cerr << "[TRTInference] Failed to set input shape" << std::endl;
                return detections;
            }
            // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Input shape set successfully");
        }
        else
        {
            // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: No dynamic shapes detected");
        }

        // Step 8e: Create CUDA stream and run inference
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Creating CUDA stream...");
        cudaStream_t stream;
        cuda_status = cudaStreamCreate(&stream);
        if (cuda_status != cudaSuccess)
        {
            std::cerr << "[TRTInference] Failed to create CUDA stream: " << cudaGetErrorString(cuda_status) << std::endl;
            return detections;
        }

        // Validate context state before inference
        if (!context_->allInputDimensionsSpecified())
        {
            std::cerr << "[TRTInference] Not all input dimensions are specified" << std::endl;
            cudaStreamDestroy(stream);
            return detections;
        }
        // Try legacy executeV2 method for better compatibility with TensorRT 10.3

        // Prepare bindings array for executeV2
        void *bindings[2];
        bindings[0] = gpu_input_buffer_;  // input tensor
        bindings[1] = gpu_output_buffer_; // output tensor

        bool status = context_->executeV2(bindings);

        if (!status)
        {
            std::cerr << "[TRTInference] Legacy executeV2 inference execution failed" << std::endl;
            cudaStreamDestroy(stream);
            return detections;
        }

        // Step 8f: Synchronize to ensure completion
        cuda_status = cudaStreamSynchronize(stream);
        if (cuda_status != cudaSuccess)
        {
            std::cerr << "[TRTInference] Failed to synchronize CUDA stream: " << cudaGetErrorString(cuda_status) << std::endl;
            cudaStreamDestroy(stream);
            return detections;
        }

        // Clean up stream
        cudaStreamDestroy(stream);

        // Step 8g: Copy output data to CPU
        cuda_status = cudaMemcpy(cpu_output_buffer_, gpu_output_buffer_, output_size_ * sizeof(float), cudaMemcpyDeviceToHost);
        if (cuda_status != cudaSuccess)
        {
            std::cerr << "[TRTInference] Failed to copy output data from GPU: " << cudaGetErrorString(cuda_status) << std::endl;
            return detections;
        }

        // Step 8h: Post-process detections
        postprocessDetections(cpu_output_buffer_, detections, image.cols, image.rows);
        std::cout << "[TRTInference] === INFERENCE DEBUG: Completed successfully, found " << detections.size() << " person detections ===" << std::endl;
        return detections;
    }
    catch (const std::exception &e)
    {
        std::cerr << "[TRTInference] Exception during inference: " << e.what() << std::endl;
        return detections;
    }
    catch (...)
    {
        std::cerr << "[TRTInference] Unknown exception during inference" << std::endl;
        return detections;
 }
    return detections;
}

void TrtInference::preprocessImage(const cv::Mat &image, float *input_data)
{
    // Resize image to input size (640x640 for YOLOv8)
    cv::Mat resized_image;
    cv::resize(image, resized_image, cv::Size(input_width_, input_height_));

    // Convert BGR to RGB and normalize
    cv::Mat rgb_image;
    cv::cvtColor(resized_image, rgb_image, cv::COLOR_BGR2RGB);
    rgb_image.convertTo(rgb_image, CV_32F, 1.0 / 255.0);

    // HWC to CHW format (Height-Width-Channels to Channels-Height-Width)
    std::vector<cv::Mat> channels(3);
    cv::split(rgb_image, channels);

    int channel_size = input_width_ * input_height_;
    for (int c = 0; c < 3; ++c)
    {
        std::memcpy(input_data + c * channel_size, channels[c].data, channel_size * sizeof(float));
    }
}

void TrtInference::postprocessDetections(float *output_data, std::vector<vision_msgs::msg::Detection2D> &detections, int img_width, int img_height)
{
    detections.clear();

    // YOLO11n output format: [1, 84, 8400] where 84 = 4 (bbox) + 80 (classes)
    int num_classes = 80;
    int num_detections = 8400; // Standard YOLO11n detection count

    if (output_size_ != num_detections * (4 + num_classes))
    {
        std::cerr << "[TRTInference] Unexpected output size: " << output_size_ << ", expected: " << (num_detections * (4 + num_classes)) << std::endl;
        num_detections = output_size_ / (4 + num_classes);
    }

    std::cerr << "[TRTInference] Processing " << num_detections << " potential detections" << std::endl;

    struct BBox
    {
        float x, y, width, height;
        float score;
        int class_id;
    };
    std::vector<BBox> bboxes;

    int person_count = 0;
    int total_above_threshold = 0;

    for (int i = 0; i < num_detections; ++i)
    {
        // YOLOv8 output is in format [1, 84, 8400]
        // Extract bounding box (cx, cy, w, h) - first 4 rows
        float cx = output_data[0 * num_detections + i]; // x center
        float cy = output_data[1 * num_detections + i]; // y center
        float w = output_data[2 * num_detections + i];  // width
        float h = output_data[3 * num_detections + i];  // height

        // Get best class from rows 4-83 (80 classes)
        float max_score = -1.0f;
        int class_id = -1;
        for (int c = 0; c < 80; ++c)
        {
            float score = output_data[(4 + c) * num_detections + i];
            if (score > max_score)
            {
                max_score = score;
                class_id = c;
            }
        }

        // Only process person detections (class_id == 0 in COCO)
        if (max_score >= confidence_threshold_)
        {
            total_above_threshold++;
            if (class_id == 0)
            {
                person_count++;
                BBox box;
                // Convert from normalized coordinates to pixel coordinates
                box.x = (cx - w / 2.0f) * img_width / input_width_;
                box.y = (cy - h / 2.0f) * img_height / input_height_;
                box.width = w * img_width / input_width_;
                box.height = h * img_height / input_height_;
                box.score = max_score;
                box.class_id = class_id;
                bboxes.push_back(box);
            }
        }
    }

    // Apply Non-Maximum Suppression
    std::sort(bboxes.begin(), bboxes.end(),
              [](const BBox &a, const BBox &b)
              { return a.score > b.score; });

    // Intersection over Union (IoU) thresholding
    auto iou = [](const BBox &a, const BBox &b)
    {
        float x1 = std::max(a.x, b.x);
        float y1 = std::max(a.y, b.y);
        float x2 = std::min(a.x + a.width, b.x + b.width);
        float y2 = std::min(a.y + a.height, b.y + b.height);

        float intersection = std::max(0.0f, x2 - x1) * std::max(0.0f, y2 - y1);
        float union_area = a.width * a.height + b.width * b.height - intersection;

        return intersection / union_area;
    };

    std::vector<BBox> final_boxes;
    for (auto &box : bboxes)
    {
        bool keep = true;
        for (const auto &final_box : final_boxes)
        {
            if (iou(box, final_box) > nms_threshold_)
            {
                keep = false;
                break;
            }
        }
        if (keep)
            final_boxes.push_back(box);
    }

    // Convert to ROS detections
    for (const auto &box : final_boxes)
    {
        vision_msgs::msg::Detection2D detection;

        // Set bounding box
        detection.bbox.center.position.x = box.x + box.width / 2.0;
        detection.bbox.center.position.y = box.y + box.height / 2.0;
        detection.bbox.center.theta = 0.0;
        detection.bbox.size_x = box.width;
        detection.bbox.size_y = box.height;

        // Set detection result
        vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
        hypothesis.hypothesis.class_id = std::to_string(box.class_id);
        hypothesis.hypothesis.score = box.score;

        detection.results.push_back(hypothesis);

        detections.push_back(detection);
    }
    std::cout << "[TRTInference] Post-processing complete: " << total_above_threshold << " total above threshold, " << person_count << " persons, " << detections.size() << " final detections" << std::endl;
}