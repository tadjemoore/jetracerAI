#include "pedestrian_fusion/pedestrian_fusion_node.hpp"

using namespace std::chrono_literals;

PedestrianFusionNode::PedestrianFusionNode() : Node("pedestrian_fusion_node")
{
    RCLCPP_INFO(this->get_logger(), "Initializing pedestrian fusion node (Step 7: Memory allocation)...");
    
    // Initialize all TensorRT pointers and variables
    runtime_ = nullptr;
    engine_ = nullptr;
    context_ = nullptr;
    
    gpu_input_buffer_ = nullptr;
    gpu_output_buffer_ = nullptr;
    cpu_input_buffer_ = nullptr;
    cpu_output_buffer_ = nullptr;
    
    input_size_ = 0;
    output_size_ = 0;
    input_width_ = 640;  // YOLOv8 standard input size
    input_height_ = 640;
    
    confidence_threshold_ = 0.5f;
    nms_threshold_ = 0.4f;
    
    RCLCPP_INFO(this->get_logger(), "TensorRT variables initialized");
    
    // Load TensorRT engine using our working method
    std::string engine_path = "/opt/jetson-inference/data/networks/yolov8/yolov8n_fp16.engine";
    if (load_engine(engine_path)) {
        RCLCPP_INFO(this->get_logger(), "TensorRT engine loaded successfully!");
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to load TensorRT engine - running without inference");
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

    // detections publisher
    detections_pub_ = this->create_publisher<vision_msgs::msg::Detection2DArray>("/detections", rclcpp::QoS(10));

    RCLCPP_INFO(this->get_logger(), "Subscribed to topics:");
    RCLCPP_INFO(this->get_logger(), "  - /image_raw (camera images)");
    RCLCPP_INFO(this->get_logger(), "Publishing to topics:");
    RCLCPP_INFO(this->get_logger(), "  - /detections (person detections)");

    RCLCPP_INFO(this->get_logger(), "Pedestrian fusion node started");
}

PedestrianFusionNode::~PedestrianFusionNode()
{
    RCLCPP_INFO(this->get_logger(), "Node shutting down - cleaning up TensorRT resources");
    
    // Clean up memory buffers (if allocated)
    if (cpu_input_buffer_) {
        delete[] cpu_input_buffer_;
        cpu_input_buffer_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up CPU input buffer");
    }
    
    if (cpu_output_buffer_) {
        delete[] cpu_output_buffer_;
        cpu_output_buffer_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up CPU output buffer");
    }
    
    if (gpu_input_buffer_) {
        cudaFree(gpu_input_buffer_);
        gpu_input_buffer_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up GPU input buffer");
    }
    
    if (gpu_output_buffer_) {
        cudaFree(gpu_output_buffer_);
        gpu_output_buffer_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up GPU output buffer");
    }
    
    // Clean up TensorRT objects
    if (context_) {
        delete context_;
        context_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up TensorRT context");
    }
    
    if (engine_) {
        delete engine_;
        engine_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up TensorRT engine");
    }
    
    if (runtime_) {
        delete runtime_;
        runtime_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up TensorRT runtime");
    }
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
        
        // Run inference (placeholder for now)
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
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Exception in image callback: %s", e.what());
    }
}

bool PedestrianFusionNode::load_engine(const std::string& engine_path)
{
    try {
        TrtLogger trt_logger;

        // Create TensorRT runtime
        RCLCPP_INFO(this->get_logger(), "Creating TensorRT runtime...");
        runtime_ = nvinfer1::createInferRuntime(trt_logger);
        if (!runtime_) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create TensorRT runtime");
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "TensorRT runtime created successfully!");

        // Read engine file
        RCLCPP_INFO(this->get_logger(), "Reading engine file: %s", engine_path.c_str());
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
        RCLCPP_INFO(this->get_logger(), "Engine file read successfully (%zu bytes)", size);
        
        // Deserialize engine
        RCLCPP_INFO(this->get_logger(), "Deserializing CUDA engine...");
        engine_ = runtime_->deserializeCudaEngine(engine_data.data(), size);
        if (!engine_) {
            RCLCPP_ERROR(this->get_logger(), "Failed to deserialize CUDA engine");
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "Engine deserialized successfully!");
        
        // Create execution context
        RCLCPP_INFO(this->get_logger(), "Creating execution context...");
        context_ = engine_->createExecutionContext();
        if (!context_) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create execution context");
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "Execution context created successfully!");
        
        // Get tensor information (but don't allocate memory yet)
        int num_io_tensors = engine_->getNbIOTensors();
        RCLCPP_INFO(this->get_logger(), "Engine has %d IO tensors", num_io_tensors);
        
        if (num_io_tensors < 2) {
            RCLCPP_ERROR(this->get_logger(), "Engine doesn't have enough IO tensors (expected 2, got %d)", num_io_tensors);
            return false;
        }
        
        input_tensor_name_ = engine_->getIOTensorName(0);
        output_tensor_name_ = engine_->getIOTensorName(1);
        RCLCPP_INFO(this->get_logger(), "Input tensor: %s", input_tensor_name_.c_str());
        RCLCPP_INFO(this->get_logger(), "Output tensor: %s", output_tensor_name_.c_str());
        
        // Get tensor dimensions
        nvinfer1::Dims input_dims = engine_->getTensorShape(input_tensor_name_.c_str());
        nvinfer1::Dims output_dims = engine_->getTensorShape(output_tensor_name_.c_str());
        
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
        
        // Step 7: Allocate GPU and CPU memory
        RCLCPP_INFO(this->get_logger(), "Allocating GPU memory...");
        cudaError_t cuda_status;
        
        cuda_status = cudaMalloc(&gpu_input_buffer_, input_size_ * sizeof(float));
        if (cuda_status != cudaSuccess) {
            RCLCPP_ERROR(this->get_logger(), "Failed to allocate GPU input buffer: %s", cudaGetErrorString(cuda_status));
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "GPU input buffer allocated (%d floats)", input_size_);
        
        cuda_status = cudaMalloc(&gpu_output_buffer_, output_size_ * sizeof(float));
        if (cuda_status != cudaSuccess) {
            RCLCPP_ERROR(this->get_logger(), "Failed to allocate GPU output buffer: %s", cudaGetErrorString(cuda_status));
            cudaFree(gpu_input_buffer_);
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "GPU output buffer allocated (%d floats)", output_size_);
        
        // Allocate CPU memory
        RCLCPP_INFO(this->get_logger(), "Allocating CPU memory...");
        try {
            cpu_input_buffer_ = new float[input_size_];
            cpu_output_buffer_ = new float[output_size_];
            RCLCPP_INFO(this->get_logger(), "CPU buffers allocated successfully");
        } catch (const std::bad_alloc& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to allocate CPU buffers: %s", e.what());
            cudaFree(gpu_input_buffer_);
            cudaFree(gpu_output_buffer_);
            return false;
        }
        
        RCLCPP_INFO(this->get_logger(), "TensorRT engine setup completed with memory allocation");
        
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
    RCLCPP_INFO(this->get_logger(), "Running inference on image %dx%d (placeholder for now)", image.cols, image.rows);
    
    // For now, just return empty detections - we'll add actual inference in the next step
    detections.clear();
    
    RCLCPP_INFO(this->get_logger(), "Inference completed, found %zu detections", detections.size());
    
    return true;
}

// Placeholder preprocessing method
void PedestrianFusionNode::preprocess_image(const cv::Mat& image, float* input_data)
{
    RCLCPP_DEBUG(this->get_logger(), "Preprocessing image %dx%d (placeholder)", image.cols, image.rows);
    // Implementation will be added in next step
}

// Placeholder postprocessing method  
void PedestrianFusionNode::postprocess_detections(float* output_data, std::vector<vision_msgs::msg::Detection2D>& detections, int img_width, int img_height)
{
    RCLCPP_DEBUG(this->get_logger(), "Postprocessing detections for %dx%d image (placeholder)", img_width, img_height);
    detections.clear();
    // Implementation will be added in next step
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