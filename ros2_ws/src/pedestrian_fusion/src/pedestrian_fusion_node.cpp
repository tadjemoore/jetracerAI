#include "pedestrian_fusion/pedestrian_fusion_node.hpp"

using namespace std::chrono_literals;

PedestrianFusionNode::PedestrianFusionNode() : Node("pedestrian_fusion_node")
{
    RCLCPP_INFO(this->get_logger(), "Initializing pedestrian fusion node (Step 8: Full inference test)...");
    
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
    
    // annotated image publisher for visualization
    annotated_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/annotated_image", rclcpp::QoS(10));

    RCLCPP_INFO(this->get_logger(), "Subscribed to topics:");
    RCLCPP_INFO(this->get_logger(), "  - /image_raw (camera images)");
    RCLCPP_INFO(this->get_logger(), "Publishing to topics:");
    RCLCPP_INFO(this->get_logger(), "  - /detections (person detections)");
    RCLCPP_INFO(this->get_logger(), "  - /annotated_image (visualization)");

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
            
            // Create annotated image for visualization
            cv::Mat annotated_image = image.clone();
            draw_detections(annotated_image, detections);
            
            // Convert back to ROS message and publish
            cv_bridge::CvImage annotated_cv_image;
            annotated_cv_image.header = msg->header;
            annotated_cv_image.encoding = sensor_msgs::image_encodings::BGR8;
            annotated_cv_image.image = annotated_image;
            annotated_image_pub_->publish(*annotated_cv_image.toImageMsg());
            
            RCLCPP_INFO(this->get_logger(), "Published %zu detections with annotations", detections.size());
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
        
        // Get tensor dimensions and log them in detail
        nvinfer1::Dims input_dims = engine_->getTensorShape(input_tensor_name_.c_str());
        nvinfer1::Dims output_dims = engine_->getTensorShape(output_tensor_name_.c_str());
        
        RCLCPP_INFO(this->get_logger(), "Input tensor dimensions: %d", input_dims.nbDims);
        for (int i = 0; i < input_dims.nbDims; ++i) {
            RCLCPP_INFO(this->get_logger(), "  Input dim[%d] = %ld", i, input_dims.d[i]);
        }
        
        RCLCPP_INFO(this->get_logger(), "Output tensor dimensions: %d", output_dims.nbDims);
        for (int i = 0; i < output_dims.nbDims; ++i) {
            RCLCPP_INFO(this->get_logger(), "  Output dim[%d] = %ld", i, output_dims.d[i]);
        }
        
        // Verify expected input format [1, 3, 640, 640]
        if (input_dims.nbDims == 4 && input_dims.d[0] == 1 && input_dims.d[1] == 3) {
            input_width_ = input_dims.d[3];
            input_height_ = input_dims.d[2];
            RCLCPP_INFO(this->get_logger(), "Engine expects input size: %dx%d", input_width_, input_height_);
        } else {
            RCLCPP_WARN(this->get_logger(), "Unexpected input tensor format!");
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
    if (!context_ || !cpu_input_buffer_ || !cpu_output_buffer_) {
        RCLCPP_WARN(this->get_logger(), "TensorRT not properly initialized - skipping inference");
        detections.clear();
        return true;
    }
    
    RCLCPP_INFO(this->get_logger(), "=== INFERENCE DEBUG: Starting inference on image %dx%d ===", image.cols, image.rows);
    
    try {
        // Step 8a: Preprocess image
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Starting image preprocessing...");
        preprocess_image(image, cpu_input_buffer_);
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Image preprocessing completed");
        
        // Step 8b: Copy input data to GPU
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Copying %d floats to GPU...", input_size_);
        cudaError_t cuda_status = cudaMemcpy(gpu_input_buffer_, cpu_input_buffer_, input_size_ * sizeof(float), cudaMemcpyHostToDevice);
        if (cuda_status != cudaSuccess) {
            RCLCPP_ERROR(this->get_logger(), "Failed to copy input data to GPU: %s", cudaGetErrorString(cuda_status));
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: GPU input copy completed");
        
        // Step 8c: Set tensor addresses for TensorRT 10
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Setting input tensor address for '%s'...", input_tensor_name_.c_str());
        if (!context_->setTensorAddress(input_tensor_name_.c_str(), gpu_input_buffer_)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to set input tensor address");
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Input tensor address set");
        
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Setting output tensor address for '%s'...", output_tensor_name_.c_str());
        if (!context_->setTensorAddress(output_tensor_name_.c_str(), gpu_output_buffer_)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to set output tensor address");
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Output tensor address set");
        
        // Step 8d: Check for dynamic shapes and set them if needed
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Checking for dynamic shapes...");
        nvinfer1::Dims input_dims = engine_->getTensorShape(input_tensor_name_.c_str());
        bool has_dynamic_shapes = false;
        for (int i = 0; i < input_dims.nbDims; ++i) {
            if (input_dims.d[i] == -1) {
                has_dynamic_shapes = true;
                RCLCPP_WARN(this->get_logger(), "Dynamic shape detected at dimension %d", i);
            }
        }
        
        if (has_dynamic_shapes) {
            RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Setting input shape for dynamic engine...");
            // Set static shape [1, 3, 640, 640] for dynamic batch size
            nvinfer1::Dims static_dims;
            static_dims.nbDims = 4;
            static_dims.d[0] = 1;  // batch size
            static_dims.d[1] = 3;  // channels
            static_dims.d[2] = 640; // height
            static_dims.d[3] = 640; // width
            
            if (!context_->setInputShape(input_tensor_name_.c_str(), static_dims)) {
                RCLCPP_ERROR(this->get_logger(), "Failed to set input shape");
                return false;
            }
            RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Input shape set successfully");
        } else {
            RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: No dynamic shapes detected");
        }
        
        // Step 8e: Create CUDA stream and run inference
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Creating CUDA stream...");
        cudaStream_t stream;
        cuda_status = cudaStreamCreate(&stream);
        if (cuda_status != cudaSuccess) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create CUDA stream: %s", cudaGetErrorString(cuda_status));
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: CUDA stream created successfully");
        
        // Validate context state before inference
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Validating execution context...");
        if (!context_->allInputDimensionsSpecified()) {
            RCLCPP_ERROR(this->get_logger(), "Not all input dimensions are specified");
            cudaStreamDestroy(stream);
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: All input dimensions specified - context valid");
        
        // Try legacy executeV2 method for better compatibility with TensorRT 10.3
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: *** TRYING LEGACY executeV2 METHOD - CRITICAL POINT ***");
        
        // Prepare bindings array for executeV2
        void* bindings[2];
        bindings[0] = gpu_input_buffer_;   // input tensor
        bindings[1] = gpu_output_buffer_;  // output tensor
        
        bool status = context_->executeV2(bindings);
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: executeV2 returned: %s", status ? "SUCCESS" : "FAILURE");
        
        if (!status) {
            RCLCPP_ERROR(this->get_logger(), "Legacy executeV2 inference execution failed");
            cudaStreamDestroy(stream);
            return false;
        }
        
        // Step 8f: Synchronize to ensure completion
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Synchronizing CUDA stream...");
        cuda_status = cudaStreamSynchronize(stream);
        if (cuda_status != cudaSuccess) {
            RCLCPP_ERROR(this->get_logger(), "Failed to synchronize CUDA stream: %s", cudaGetErrorString(cuda_status));
            cudaStreamDestroy(stream);
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: CUDA stream synchronized");
        
        // Clean up stream
        cudaStreamDestroy(stream);
        
        // Step 8g: Copy output data to CPU
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Copying %d floats from GPU...", output_size_);
        cuda_status = cudaMemcpy(cpu_output_buffer_, gpu_output_buffer_, output_size_ * sizeof(float), cudaMemcpyDeviceToHost);
        if (cuda_status != cudaSuccess) {
            RCLCPP_ERROR(this->get_logger(), "Failed to copy output data from GPU: %s", cudaGetErrorString(cuda_status));
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: GPU output copy completed");
        
        // Step 8h: Post-process detections
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Starting postprocessing...");
        postprocess_detections(cpu_output_buffer_, detections, image.cols, image.rows);
        RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Postprocessing completed");
        
        RCLCPP_INFO(this->get_logger(), "=== INFERENCE DEBUG: Completed successfully, found %zu person detections ===", detections.size());
        
        return true;
        
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Exception during inference: %s", e.what());
        return false;
    } catch (...) {
        RCLCPP_ERROR(this->get_logger(), "Unknown exception during inference");
        return false;
    }
}

// Image preprocessing for YOLOv8
void PedestrianFusionNode::preprocess_image(const cv::Mat& image, float* input_data)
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
    for (int c = 0; c < 3; ++c) {
        std::memcpy(input_data + c * channel_size, channels[c].data, channel_size * sizeof(float));
    }
}

// YOLOv8 postprocessing with person filtering
void PedestrianFusionNode::postprocess_detections(float* output_data, std::vector<vision_msgs::msg::Detection2D>& detections, int img_width, int img_height)
{
    detections.clear();
    
    // YOLOv8 output format: [1, 84, 8400] where 84 = 4 (bbox) + 80 (classes)
    int num_classes = 80;
    int num_detections = 8400;  // Standard YOLOv8 detection count
    
    if (output_size_ != num_detections * (4 + num_classes)) {
        RCLCPP_WARN(this->get_logger(), "Unexpected output size: %d, expected: %d", 
                    output_size_, num_detections * (4 + num_classes));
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
        // YOLOv8 output is in format [1, 84, 8400]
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
    
    // Intersection over Union (IoU) thresholding          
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

// Draw bounding boxes and scores on image
void PedestrianFusionNode::draw_detections(cv::Mat& image, const std::vector<vision_msgs::msg::Detection2D>& detections)
{
    for (const auto& detection : detections) {
        // Extract bounding box coordinates
        int x1 = static_cast<int>(detection.bbox.center.position.x - detection.bbox.size_x / 2.0);
        int y1 = static_cast<int>(detection.bbox.center.position.y - detection.bbox.size_y / 2.0);
        int x2 = static_cast<int>(detection.bbox.center.position.x + detection.bbox.size_x / 2.0);
        int y2 = static_cast<int>(detection.bbox.center.position.y + detection.bbox.size_y / 2.0);
        
        // Clamp coordinates to image bounds
        x1 = std::max(0, std::min(x1, image.cols - 1));
        y1 = std::max(0, std::min(y1, image.rows - 1));
        x2 = std::max(0, std::min(x2, image.cols - 1));
        y2 = std::max(0, std::min(y2, image.rows - 1));
        
        // Draw bounding box rectangle (green color)
        cv::rectangle(image, cv::Point(x1, y1), cv::Point(x2, y2), cv::Scalar(0, 255, 0), 2);
        
        // Get confidence score
        float confidence = 0.0f;
        if (!detection.results.empty()) {
            confidence = detection.results[0].hypothesis.score;
        }
        
        // Create label text
        std::string label = "Person: " + std::to_string(static_cast<int>(confidence * 100)) + "%";
        
        // Calculate text size for background rectangle
        int baseline = 0;
        cv::Size text_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.6, 2, &baseline);
        
        // Draw filled rectangle as background for text
        cv::rectangle(image, 
                     cv::Point(x1, y1 - text_size.height - 10),
                     cv::Point(x1 + text_size.width, y1),
                     cv::Scalar(0, 255, 0), -1);
        
        // Draw text label (white color)
        cv::putText(image, label, 
                   cv::Point(x1, y1 - 5),
                   cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
    }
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