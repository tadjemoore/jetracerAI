#include "pedestrian_fusion/pedestrian_fusion_node.hpp"

//TODO: replace TODOs with actual implementations
// and remove placeholder comment
// add camera camera configuration file
using namespace std::chrono_literals;
class TrtLogger:public nvinfer1::ILogger {
public:
    void log(nvinfer1::ILogger::Severity severity, const char* msg) noexcept override {
        if (severity <= Severity::kWARNING) {
            RCLCPP_INFO(rclcpp::get_logger("TensorRT"), "[TRT] %s", msg);
        }
    }
};

PedestrianFusionNode::PedestrianFusionNode() : Node("pedestrian_fusion_node"),
    runtime_(nullptr),
    engine_(nullptr),
    context_(nullptr),
    gpu_input_buffer_(nullptr),
    gpu_output_buffer_(nullptr),
    cpu_input_buffer_(nullptr),
    cpu_output_buffer_(nullptr),
    input_width_(640),
    input_height_(640),
    num_classes_(80),
    confidence_threshold_(0.25),  // Lower threshold for testing
    nms_threshold_(0.4)
{
    RCLCPP_INFO(this->get_logger(), "Initializing pedestrian fusion node...");
    
    // Load TensorRT engine
    std::string engine_path = "/jetson-inference/data/networks/yolov8/yolov8n_fp16.engine";
    RCLCPP_INFO(this->get_logger(), "About to load TensorRT engine from: %s", engine_path.c_str());
    
    // Re-enable TensorRT loading with detailed error checking
    if (!load_engine(engine_path)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load TensorRT engine from %s", engine_path.c_str());
        RCLCPP_WARN(this->get_logger(), "Continuing without TensorRT - inference will be disabled");
        // Don't return, continue without TensorRT for now
    } else {
        RCLCPP_INFO(this->get_logger(), "TensorRT engine loaded successfully, continuing initialization...");
    }
    
    // camera intrinsics (example, replace with calibration)
    fx_ = 615.0;
    fy_ = 615.0;
    cx_ = 320.0;
    cy_ = 240.0;

    tf_buffer_=std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_=std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // subscribe to camera images for inference
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/image_raw", 10,
        std::bind(&PedestrianFusionNode::image_callback, this, std::placeholders::_1));

    // subscribe to camera images
    // camera_detections_sub_ = this->create_subscription<vision_msgs::msg::Detection2DArray>(
    //     "/camera/detections", 10,
    //     std::bind(&PedestrianFusionNode::camera_detections_callback, this, std::placeholders::_1));
    
    // lidar detections
    // lidar_detections_sub_ = this->create_subscription<vision_msgs::msg::Detection2DArray>(
    //     "/lidar/detections", 10,
    //     std::bind(&PedestrianFusionNode::lidar_detections_callback, this, std::placeholders::_1));
            
    // pedestrian publisher
    // pedestrian_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/pedestrian_states", 10);
    
    // detections publisher
    detections_pub_ = this->create_publisher<vision_msgs::msg::Detection2DArray>("/detections", rclcpp::QoS(10));

    RCLCPP_INFO(this->get_logger(), "Subscribed to topics:");
    RCLCPP_INFO(this->get_logger(), "  - /image_raw (camera images)");
    // RCLCPP_INFO(this->get_logger(), "  - /camera/detections (camera detections)");
    // RCLCPP_INFO(this->get_logger(), "  - /lidar/detections (lidar detections)");
    RCLCPP_INFO(this->get_logger(), "Publishing to topics:");
    RCLCPP_INFO(this->get_logger(), "  - /detections (person detections)");
    // RCLCPP_INFO(this->get_logger(), "  - /pedestrian_states (fused poses)");

    RCLCPP_INFO(this->get_logger(), "Pedestrian fusion node started");
}

PedestrianFusionNode::~PedestrianFusionNode()
{
    // Clean up TensorRT resources
    if (cpu_input_buffer_) delete[] cpu_input_buffer_;
    if (cpu_output_buffer_) delete[] cpu_output_buffer_;
    if (gpu_input_buffer_) cudaFree(gpu_input_buffer_);
    if (gpu_output_buffer_) cudaFree(gpu_output_buffer_);
    context_ = nullptr;
    engine_=nullptr;
    runtime_=nullptr;
}

void PedestrianFusionNode::camera_detections_callback(
    const vision_msgs::msg::Detection2DArray::ConstSharedPtr& detections_msg)
{
    RCLCPP_INFO(this->get_logger(), "Received camera detections with %zu detections", detections_msg->detections.size());
    // Temporarily disable fusion functionality
    /*
    camera_detections_.clear();
    for (const auto& detection : detections_msg->detections) {
        geometry_msgs::msg::Pose pose;
        pose.position.x = detection.bbox.center.position.x;
        pose.position.y = detection.bbox.center.position.y;
        pose.position.z = 0.0; // Assuming ground level
        camera_detections_.push_back(pose);
    }
    fuse_results();
    */
}

void PedestrianFusionNode::lidar_detections_callback(
    const vision_msgs::msg::Detection2DArray::ConstSharedPtr& detections_msg)
{
    RCLCPP_INFO(this->get_logger(), "Received lidar detections with %zu detections", detections_msg->detections.size());
    // Completely disable lidar functionality for debugging
    /*
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

    // replace with RPLiDAR A1
    for (const auto& detection : detections_msg->detections) {
        geometry_msgs::msg::Pose pose;
        pose.position.x = detection.bbox.center.position.x;
        pose.position.y = detection.bbox.center.position.y;
        pose.position.z = 0.0; // Assuming ground level
        lidar_detections_.push_back(pose);
    }
    fuse_results();
    */
}

void PedestrianFusionNode::fuse_results()
{
    RCLCPP_INFO(this->get_logger(), "fuse_results called - disabled for debugging");
    // Completely disable fusion for debugging
    /*
    //TODO: add EKF
    geometry_msgs::msg::PoseArray poses;
    poses.header.stamp = this->now();
    poses.header.frame_id = "base_link";

    // placeholder, merge camera, lidar, and people detections
    // poses.poses.insert(poses.poses.end(), camera_detections_.begin(), camera_detections_.end());
    // poses.poses.insert(poses.poses.end(), lidar_detections_.begin(), lidar_detections_.end());

    poses.poses = camera_detections_;

    pedestrian_pub_->publish(poses);
    */
}

void PedestrianFusionNode::image_callback(const sensor_msgs::msg::Image::ConstSharedPtr& msg)
{
    RCLCPP_INFO(this->get_logger(), "Received image %dx%d", msg->width, msg->height);
    
    try {
        // Convert ROS image to OpenCV Mat
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        cv::Mat image = cv_ptr->image;
        
        // Run inference
        std::vector<vision_msgs::msg::Detection2D> detections;
        if (do_inference(image, detections)) {
            // Publish detections
            vision_msgs::msg::Detection2DArray detection_array;
            detection_array.header = msg->header;
            detection_array.detections = detections;
            detections_pub_->publish(detection_array);
            
            RCLCPP_INFO(this->get_logger(), "Published %zu detections", detections.size());
        } else {
            RCLCPP_WARN(this->get_logger(), "Inference failed");
        }
    } catch (cv_bridge::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
    }
}

bool PedestrianFusionNode::load_engine(const std::string& engine_path)
{
    try {
        TrtLogger trt_logger;

        // Read engine file
        std::ifstream file(engine_path, std::ios::binary);
        if (!file.good()) {
            RCLCPP_ERROR(this->get_logger(), "Cannot read engine file: %s", engine_path.c_str());
            return false;
        }
        
        file.seekg(0, std::ios::end);
        size_t size = file.tellg();
        file.seekg(0, std::ios::beg);
        
        std::vector<char> engine_data(size);
        file.read(engine_data.data(), size);
        file.close();
        
        RCLCPP_INFO(this->get_logger(), "Read engine file of size %zu bytes", size);
        
        // Initialize TensorRT
        RCLCPP_INFO(this->get_logger(), "Creating TensorRT runtime...");
        runtime_ = nvinfer1::createInferRuntime(trt_logger);
        if (!runtime_) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create TensorRT runtime");
            return false;
        }
        
        RCLCPP_INFO(this->get_logger(), "Deserializing CUDA engine...");
        engine_ = runtime_->deserializeCudaEngine(engine_data.data(), size);
        if (!engine_) {
            RCLCPP_ERROR(this->get_logger(), "Failed to deserialize CUDA engine");
            return false;
        }
        
        RCLCPP_INFO(this->get_logger(), "Creating execution context...");
        context_ = engine_->createExecutionContext();
        if (!context_) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create execution context");
            return false;
        }
    
    // Get tensor names for TensorRT 10
    int num_io_tensors = engine_->getNbIOTensors();
    RCLCPP_INFO(this->get_logger(), "Engine has %d IO tensors", num_io_tensors);
    
    if (num_io_tensors < 2) {
        RCLCPP_ERROR(this->get_logger(), "Engine doesn't have enough IO tensors (expected 2, got %d)", num_io_tensors);
        return false;
    }
    
    // List all tensor names for debugging
    for (int i = 0; i < num_io_tensors; ++i) {
        const char* tensor_name = engine_->getIOTensorName(i);
        nvinfer1::TensorIOMode io_mode = engine_->getTensorIOMode(tensor_name);
        RCLCPP_INFO(this->get_logger(), "Tensor %d: %s (mode: %s)", 
                    i, tensor_name, 
                    (io_mode == nvinfer1::TensorIOMode::kINPUT) ? "INPUT" : "OUTPUT");
    }
    
    std::string input_name = engine_->getIOTensorName(0);  // Get input tensor name
    std::string output_name = engine_->getIOTensorName(1); // Get output tensor name
    
    RCLCPP_INFO(this->get_logger(), "Using Input tensor: %s", input_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Using Output tensor: %s", output_name.c_str());
    
    // Set input shape for dynamic shapes (TensorRT 10)
    RCLCPP_INFO(this->get_logger(), "Getting tensor shapes...");
    nvinfer1::Dims input_dims = engine_->getTensorShape(input_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Got input dimensions");
    nvinfer1::Dims output_dims = engine_->getTensorShape(output_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Got output dimensions");
    
    RCLCPP_INFO(this->get_logger(), "Input dims: %d dimensions", input_dims.nbDims);
    for (int i = 0; i < input_dims.nbDims; ++i) {
        RCLCPP_INFO(this->get_logger(), "  Dim %d: %d", i, input_dims.d[i]);
    }
    
    RCLCPP_INFO(this->get_logger(), "Output dims: %d dimensions", output_dims.nbDims);
    for (int i = 0; i < output_dims.nbDims; ++i) {
        RCLCPP_INFO(this->get_logger(), "  Dim %d: %d", i, output_dims.d[i]);
    }
    
    // Handle dynamic batch size if needed
    if (input_dims.d[0] == -1) {
        input_dims.d[0] = 1; // Set batch size to 1
        context_->setInputShape(input_name.c_str(), input_dims);
    }
    
    // Calculate tensor sizes
    input_size_ = 1;
    for (int i = 0; i < input_dims.nbDims; ++i) {
        input_size_ *= input_dims.d[i];
    }
    
    output_size_ = 1;
    for (int i = 0; i < output_dims.nbDims; ++i) {
        output_size_ *= output_dims.d[i];
    }
    
    RCLCPP_INFO(this->get_logger(), "Input size: %d, Output size: %d", input_size_, output_size_);
    
    // Allocate GPU memory
    cudaError_t cuda_status;
    cuda_status = cudaMalloc(&gpu_input_buffer_, input_size_ * sizeof(float));
    if (cuda_status != cudaSuccess) {
        RCLCPP_ERROR(this->get_logger(), "Failed to allocate GPU input buffer: %s", cudaGetErrorString(cuda_status));
        return false;
    }
    
    cuda_status = cudaMalloc(&gpu_output_buffer_, output_size_ * sizeof(float));
    if (cuda_status != cudaSuccess) {
        RCLCPP_ERROR(this->get_logger(), "Failed to allocate GPU output buffer: %s", cudaGetErrorString(cuda_status));
        cudaFree(gpu_input_buffer_);
        return false;
    }
    
    // Allocate CPU memory
    try {
        cpu_input_buffer_ = new float[input_size_];
        cpu_output_buffer_ = new float[output_size_];
    } catch (const std::bad_alloc& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to allocate CPU buffers: %s", e.what());
        cudaFree(gpu_input_buffer_);
        cudaFree(gpu_output_buffer_);
        return false;
    }
    
    // Store tensor names for inference
    input_tensor_name_ = input_name;
    output_tensor_name_ = output_name;
    
    RCLCPP_INFO(this->get_logger(), "TensorRT engine loaded successfully");
    return true;
    
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Exception in load_engine: %s", e.what());
        return false;
    } catch (...) {
        RCLCPP_ERROR(this->get_logger(), "Unknown exception in load_engine");
        return false;
    }
}

bool PedestrianFusionNode::do_inference(const cv::Mat& image, std::vector<vision_msgs::msg::Detection2D>& detections)
{
    if (!context_) {
        RCLCPP_WARN(this->get_logger(), "TensorRT context is null - inference disabled for debugging");
        detections.clear();
        return true; // Return true but with empty detections for testing
    }
    
    RCLCPP_DEBUG(this->get_logger(), "Running inference on image %dx%d", image.cols, image.rows);
    
    // Preprocess image
    preprocess_image(image, cpu_input_buffer_);
    
    // Copy input data to GPU
    cudaError_t cuda_status = cudaMemcpy(gpu_input_buffer_, cpu_input_buffer_, input_size_ * sizeof(float), cudaMemcpyHostToDevice);
    if (cuda_status != cudaSuccess) {
        RCLCPP_ERROR(this->get_logger(), "Failed to copy input data to GPU: %s", cudaGetErrorString(cuda_status));
        return false;
    }
    
    // Set tensor addresses for TensorRT 10
    if (!context_->setTensorAddress(input_tensor_name_.c_str(), gpu_input_buffer_)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to set input tensor address");
        return false;
    }
    
    if (!context_->setTensorAddress(output_tensor_name_.c_str(), gpu_output_buffer_)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to set output tensor address");
        return false;
    }
    
    // Run inference using new TensorRT 10 API
    bool status = context_->enqueueV3(0); // Use default CUDA stream (0)
    
    if (!status) {
        RCLCPP_ERROR(this->get_logger(), "Inference execution failed");
        return false;
    }
    
    // Synchronize to ensure completion
    cudaStreamSynchronize(0);
    
    // Copy output data to CPU
    cuda_status = cudaMemcpy(cpu_output_buffer_, gpu_output_buffer_, output_size_ * sizeof(float), cudaMemcpyDeviceToHost);
    if (cuda_status != cudaSuccess) {
        RCLCPP_ERROR(this->get_logger(), "Failed to copy output data from GPU: %s", cudaGetErrorString(cuda_status));
        return false;
    }
    
    // Post-process detections
    postprocess_detections(cpu_output_buffer_, detections, image.cols, image.rows);
    
    RCLCPP_INFO(this->get_logger(), "Inference completed, found %zu person detections", detections.size());
    
    return true;
}

void PedestrianFusionNode::preprocess_image(const cv::Mat& image, float* input_data)
{
    // Resize image to input size, 640x640
    cv::Mat resized_image;
    cv::resize(image, resized_image, cv::Size(input_width_, input_height_));
    
    // Convert BGR to RGB and normalize
    cv::Mat rgb_image;
    cv::cvtColor(resized_image, rgb_image, cv::COLOR_BGR2RGB);
    rgb_image.convertTo(rgb_image, CV_32F, 1.0 / 255.0);
    
    // HWC to CHW format
    std::vector<cv::Mat> channels(3);
    cv::split(rgb_image, channels);
    
    int channel_size = input_width_ * input_height_;
    for (int c = 0; c < 3; ++c) {
        std::memcpy(input_data + c * channel_size, channels[c].data, channel_size * sizeof(float));
    }
}

void PedestrianFusionNode::postprocess_detections(float* output_data, std::vector<vision_msgs::msg::Detection2D>& detections, int img_width, int img_height)
{
    detections.clear();
    
    // YOLOv8 output format: [1, 84, 8400] where 84 = 4 (bbox) + 80 (classes)
    // We need to transpose this to [8400, 84] for easier processing
    int num_classes = 80;
    int num_detections = 8400;  // Standard YOLOv8 detection count
    
    if (output_size_ != num_detections * (4 + num_classes)) {
        RCLCPP_WARN(this->get_logger(), "Unexpected output size: %d, expected: %d", 
                    output_size_, num_detections * (4 + num_classes));
        // Recalculate based on actual output size
        num_detections = output_size_ / (4 + num_classes);
    }

    RCLCPP_DEBUG(this->get_logger(), "Processing %d potential detections", num_detections);

    struct BBox {
        float x, y, width, height;
        float score;
        int class_id;
    };
    std::vector<BBox> bboxes;

    int person_count = 0;
    int total_above_threshold = 0;

    for (int i = 0; i < num_detections; ++i) {
        // YOLOv8 output is typically in format [1, 84, 8400]
        // So we need to access: output_data[bbox_idx * 8400 + i] for bbox coordinates
        // and output_data[(4 + class_idx) * 8400 + i] for class scores
        
        // Extract bounding box (cx, cy, w, h) - first 4 rows
        float cx = output_data[0 * num_detections + i];  // x center
        float cy = output_data[1 * num_detections + i];  // y center  
        float w = output_data[2 * num_detections + i];   // width
        float h = output_data[3 * num_detections + i];   // height
        
        // Get best class from rows 4-83 (80 classes)
        float max_score = -1.0f;
        int class_id = -1;
        for (int c = 0; c < 80; ++c) {
            float score = output_data[(4 + c) * num_detections + i];
            if (score > max_score) {
                max_score = score;
                class_id = c;
            }
        }

        // Only process person detections (class_id == 0 in COCO)
        if (max_score >= confidence_threshold_) {
            total_above_threshold++;
            if (class_id == 0) {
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
              [](const BBox& a, const BBox& b) { return a.score > b.score; });
    
    //Intersection over Union (IoU) thresholding          
    auto iou = [](const BBox& a, const BBox& b) {
        float x1 = std::max(a.x, b.x);
        float y1 = std::max(a.y, b.y);
        float x2 = std::min(a.x + a.width, b.x + b.width);
        float y2 = std::min(a.y + a.height, b.y + b.height);
        
        float intersection = std::max(0.0f, x2 - x1) * std::max(0.0f, y2 - y1);
        float union_area = a.width * a.height + b.width * b.height - intersection;
        
        return intersection / union_area;
    };

    std::vector<BBox> final_boxes;
    for (auto& box : bboxes) {
        bool keep = true;
        for (const auto& final_box : final_boxes) {
            if (iou(box, final_box) > nms_threshold_) {
                keep = false;
                break;
            }
        }
        if (keep) final_boxes.push_back(box);
    }

    // Convert to ROS detections
    for (const auto& box : final_boxes) {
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
    
    RCLCPP_INFO(this->get_logger(), "Post-processing complete: %d total above threshold, %d persons, %zu final detections", 
                total_above_threshold, person_count, detections.size());
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    
    try {
        RCLCPP_INFO(rclcpp::get_logger("main"), "Creating PedestrianFusionNode...");
        auto node = std::make_shared<PedestrianFusionNode>();
        RCLCPP_INFO(rclcpp::get_logger("main"), "Node created successfully, starting spin...");
        rclcpp::spin(node);
        RCLCPP_INFO(rclcpp::get_logger("main"), "Spin completed, shutting down...");
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Exception in main: %s", e.what());
        rclcpp::shutdown();
        return 1;
    } catch (...) {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Unknown exception in main");
        rclcpp::shutdown();
        return 1;
    }
    
    rclcpp::shutdown();
    return 0;
}