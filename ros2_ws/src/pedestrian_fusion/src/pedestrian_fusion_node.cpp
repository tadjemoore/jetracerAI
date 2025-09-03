#include "pedestrian_fusion/pedestrian_fusion_node.hpp"
#include <chrono>

using namespace std::chrono_literals;

PedestrianFusionNode::PedestrianFusionNode() : Node("pedestrian_fusion_node")
{
    // RCLCPP_INFO(this->get_logger(), "Initializing pedestrian fusion node (Step 8: Full inference test)...");

    // Initialize all TensorRT pointers and variables
    runtime_ = nullptr;
    engine_ = nullptr;
    context_ = nullptr;

    gpu_input_buffer_ = nullptr;
    gpu_output_buffer_ = nullptr;
    cpu_input_buffer_ = nullptr;
    cpu_output_buffer_ = nullptr;

    // Intialize avoidance system
    avoidance_system_ = std::make_unique<PedestrianAvoidance>();

    // Avoidance parameters
    avoidance_enabled_ = this->declare_parameter("avoidance_enabled", true);
    vehicle_max_speed_ = this->declare_parameter("vehicle_max_speed", 2.0);          // m/s
    avoidance_update_rate_ = this->declare_parameter("avoidance_update_rate", 20.0); // Hz

    // Configure avoidance system
    safe_distance_ = this->declare_parameter("safe_distance", 3.0);                 // meters
    double emergency_distance = this->declare_parameter("emergency_distance", 1.0); // meters
    double max_deceleration = this->declare_parameter("max_deceleration", 4.0);     // m/s^2
    double lateral_gain = this->declare_parameter("lateral_avoidance_gain", 2.0);   // gain

    // Incremental goal parameters
    this->declare_parameter("incremental_goals_enabled", true);
    this->declare_parameter("incremental_goal_distance", 3.0); // meters ahead of vehicle
    this->declare_parameter("scan_angle_range", 90.0);         // degrees
    this->declare_parameter("goal_publish_interval", 5.0);     // seconds

    incremental_goals_enabled_ = this->get_parameter("incremental_goals_enabled").as_bool();
    incremental_goal_distance_ = this->get_parameter("incremental_goal_distance").as_double();
    scan_angle_range_ = this->get_parameter("scan_angle_range").as_double();
    goal_publish_interval_ = this->get_parameter("goal_publish_interval").as_double();
    emergency_stop_active_ = false;

    avoidance_system_->setParameters(safe_distance_, emergency_distance, max_deceleration, lateral_gain);

    // Initialize vehicle state
    current_vehicle_state_.position.x = 0.0;
    current_vehicle_state_.position.y = 0.0;
    current_vehicle_state_.velocity.x = 0.0;
    current_vehicle_state_.velocity.y = 0.0;
    current_vehicle_state_.heading = 0.0;
    current_vehicle_state_.speed = 0.0;

    // TRT parameters
    input_size_ = 0;
    output_size_ = 0;
    input_width_ = 640; // YOLO standard input size
    input_height_ = 640;

    confidence_threshold_ = 0.3f;
    nms_threshold_ = 0.4f;

    // LiDAR processing parameters
    leg_diameter_min_ = 0.1;      // 10cm minimum leg diameter
    leg_diameter_max_ = 0.25;     // 25cm maximum leg diameter
    leg_separation_max_ = 0.8;    // 80cm max distance between legs
    association_threshold_ = 1.0; // 1m threshold for sensor fusion

    // DBSCAN parameters for LiDAR clustering
    dbscan_eps_ = 0.20;     // 20cm maximum distance between points in a cluster
    dbscan_min_points_ = 6; // Minimum 6 points required to form a cluster

    // Trajectory tracking
    next_track_id_ = 1;
    track_timeout_ = 2.0; // 2 seconds before track is lost

    // RCLCPP_INFO(this->get_logger(), "TensorRT variables initialized");

    // Load TensorRT engine using our working method
    std::string engine_path = "/opt/jetson-inference/data/networks/yolo11/yolo11n.engine";
    if (load_engine(engine_path))
    {
        // RCLCPP_INFO(this->get_logger(), "TensorRT engine loaded successfully!");
    }
    else
    {
        // RCLCPP_ERROR(this->get_logger(), "Failed to load TensorRT engine - running without inference");
    }

    // Camera intrinsics (example, replace with calibration)
    fx_ = 615.0;
    fy_ = 615.0;
    cx_ = 320.0; // Half of 640 (image width)
    cy_ = 240.0; // Half of 480 (image height)

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Waypoint navigation
    waypoint_nav_active_ = false;
    current_waypoint_index_ = 0;
    last_waypoint_time_ = this->now();
    // Create navigation action client (replaces nav_commander_)
    navigate_action_client_ = rclcpp_action::create_client<NavigateToPose>(
        this, "navigate_to_pose");

    RCLCPP_INFO(this->get_logger(), "Waiting for navigation action server...");

    auto check_action_server = [this]()
    {
        if (navigate_action_client_->wait_for_action_server(std::chrono::seconds(5)))
        {
            RCLCPP_INFO(this->get_logger(), "Navigation action server ready!");
            return true;
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Navigation action server not available yet. Will retry when needed.");
            return false;
        }
    };

    // Try for 30 seconds
    int attempts = 0;
    while (attempts < 30 && !check_action_server())
    {
        RCLCPP_WARN(this->get_logger(), "Waiting for navigation action server... attempt %d", attempts++);
        rclcpp::sleep_for(std::chrono::seconds(1));
    }

    if (attempts >= 30)
    {
        RCLCPP_ERROR(this->get_logger(), "Navigation action server not available after 30 seconds");
    }
    else
    {
        RCLCPP_INFO(this->get_logger(), "Navigation action server is available.");
    }

    // Subscribe to camera images for inference
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/image_raw", 10,
        std::bind(&PedestrianFusionNode::image_callback, this, std::placeholders::_1));

    // Subscribe to LiDAR scans for leg detection
    lidar_scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&PedestrianFusionNode::lidar_scan_callback, this, std::placeholders::_1));

    // Pedestrian avoidance subscriptions
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        std::bind(&PedestrianFusionNode::cmd_vel_callback, this, std::placeholders::_1));
    vehicle_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/vehicle_pose", 10,
        std::bind(&PedestrianFusionNode::vehicle_state_callback, this, std::placeholders::_1));

    // Waypoint navigation subscriptions
    waypoint_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/waypoint", 10,
        std::bind(&PedestrianFusionNode::waypoint_callback, this, std::placeholders::_1));
    waypoint_path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        "/waypoint_path", 10,
        std::bind(&PedestrianFusionNode::waypoint_path_callback, this, std::placeholders::_1));
    nav_status_sub_ = this->create_subscription<action_msgs::msg::GoalStatusArray>(
        "/navigate_to_pose/_action/status", 10,
        std::bind(&PedestrianFusionNode::nav_status_callback, this, std::placeholders::_1));

    if (incremental_goals_enabled_)
    {
        incremental_goal_timer_ = this->create_wall_timer(
            std::chrono::duration<double>(goal_publish_interval_),
            std::bind(&PedestrianFusionNode::publish_incremental_goal, this));

        RCLCPP_INFO(this->get_logger(), "Incremental goal publishing enabled (%.1fm every %.1fs)",
                    incremental_goal_distance_, goal_publish_interval_);
    }

    // Detections publisher
    detections_pub_ = this->create_publisher<vision_msgs::msg::Detection2DArray>("/detections", rclcpp::QoS(10));

    // Annotated image publisher for visualization
    annotated_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/annotated_image", rclcpp::QoS(10));

    // Pedestrian tracking publishers
    pedestrian_tracks_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/pedestrian_tracks", rclcpp::QoS(10));
    predicted_trajectories_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/predicted_trajectories", rclcpp::QoS(10));

    // Pedestrian avoidance publishers
    safe_cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/safe_cmd_vel", rclcpp::QoS(10));
    emergency_stop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/emergency_stop", rclcpp::QoS(10));
    avoidance_viz_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/avoidance_visualization", rclcpp::QoS(10));

    // Waypoint navigation publishers
    nav_status_pub_ = this->create_publisher<std_msgs::msg::String>(
        "/nav_status", rclcpp::QoS(10));
    waypoint_path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
        "/planned_waypoint_path", rclcpp::QoS(10));

    // Avoidance timer
    auto timer_period = std::chrono::milliseconds(static_cast<int>(1000.0 / avoidance_update_rate_));
    avoidance_timer_ = this->create_wall_timer(
        timer_period, std::bind(&PedestrianFusionNode::avoidance_timer_callback, this));

    // Waypoint timer, updated every 1 second
    waypoint_timer_ = this->create_wall_timer(
        1000ms, std::bind(&PedestrianFusionNode::waypoint_timer_callback, this));
    RCLCPP_INFO(this->get_logger(), "Waypoint timer initialized");
    RCLCPP_INFO(this->get_logger(), "Send waypoints to /waypoint or /waypoint_path topics");

    // RCLCPP_INFO(this->get_logger(), "Subscribed to topics:");
    // RCLCPP_INFO(this->get_logger(), "  - /image_raw (camera images)");
    // RCLCPP_INFO(this->get_logger(), "  - /scan (LiDAR scans)");
    // RCLCPP_INFO(this->get_logger(), "Publishing to topics:");
    // RCLCPP_INFO(this->get_logger(), "  - /detections (person detections)");
    // RCLCPP_INFO(this->get_logger(), "  - /annotated_image (visualization)");
    // RCLCPP_INFO(this->get_logger(), "  - /pedestrian_tracks (fused tracks)");
    // RCLCPP_INFO(this->get_logger(), "  - /predicted_trajectories (trajectory prediction)");

    RCLCPP_INFO(this->get_logger(), "Pedestrian fusion node started");
}

PedestrianFusionNode::~PedestrianFusionNode()
{
    // RCLCPP_INFO(this->get_logger(), "Node shutting down - cleaning up TensorRT resources");

    // Clean up memory buffers (if allocated)
    if (cpu_input_buffer_)
    {
        delete[] cpu_input_buffer_;
        cpu_input_buffer_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up CPU input buffer");
    }

    if (cpu_output_buffer_)
    {
        delete[] cpu_output_buffer_;
        cpu_output_buffer_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up CPU output buffer");
    }

    if (gpu_input_buffer_)
    {
        cudaFree(gpu_input_buffer_);
        gpu_input_buffer_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up GPU input buffer");
    }

    if (gpu_output_buffer_)
    {
        cudaFree(gpu_output_buffer_);
        gpu_output_buffer_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up GPU output buffer");
    }

    // Clean up TensorRT objects
    if (context_)
    {
        delete context_;
        context_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up TensorRT context");
    }

    if (engine_)
    {
        delete engine_;
        engine_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up TensorRT engine");
    }

    if (runtime_)
    {
        delete runtime_;
        runtime_ = nullptr;
        RCLCPP_INFO(this->get_logger(), "Cleaned up TensorRT runtime");
    }
}

void PedestrianFusionNode::image_callback(const sensor_msgs::msg::Image::ConstSharedPtr &msg)
{
    // DEBUG: Check message frame_id
    // RCLCPP_INFO(this->get_logger(), "DEBUG: Received image with frame_id: '%s'",
    //             msg->header.frame_id.c_str());

    if (msg->header.frame_id.empty())
    {
        RCLCPP_WARN(this->get_logger(), "WARNING: Image message has empty frame_id!");
    }

    // RCLCPP_INFO(this->get_logger(), "Received image %dx%d", msg->width, msg->height);

    try
    {
        // Convert ROS image to OpenCV Mat
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        cv::Mat image = cv_ptr->image;

        // Run inference
        std::vector<vision_msgs::msg::Detection2D> detections;
        if (do_inference(image, detections))
        {
            // Store current camera detections for fusion
            current_camera_detections_ = detections;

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

            // Trigger sensor fusion if we have both camera and LiDAR data
            associate_detections();
            update_pedestrian_tracks();
            predict_trajectories();

            // RCLCPP_INFO(this->get_logger(), "Published %zu detections with annotations", detections.size());
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Inference failed");
        }
    }
    catch (cv_bridge::Exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Exception in image callback: %s", e.what());
    }
}

bool PedestrianFusionNode::load_engine(const std::string &engine_path)
{
    try
    {
        TrtLogger trt_logger;

        // Create TensorRT runtime
        // RCLCPP_INFO(this->get_logger(), "Creating TensorRT runtime...");
        runtime_ = nvinfer1::createInferRuntime(trt_logger);
        if (!runtime_)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to create TensorRT runtime");
            return false;
        }
        // RCLCPP_INFO(this->get_logger(), "TensorRT runtime created successfully!");

        // Read engine file
        // RCLCPP_INFO(this->get_logger(), "Reading engine file: %s", engine_path.c_str());
        std::ifstream file(engine_path, std::ios::binary);
        if (!file.good())
        {
            RCLCPP_ERROR(this->get_logger(), "Cannot read engine file: %s", engine_path.c_str());
            return false;
        }

        file.seekg(0, std::ios::end);
        size_t size = file.tellg();
        file.seekg(0, std::ios::beg);

        std::vector<char> engine_data(size);
        file.read(engine_data.data(), size);
        file.close();
        // RCLCPP_INFO(this->get_logger(), "Engine file read successfully (%zu bytes)", size);

        // Deserialize engine
        // RCLCPP_INFO(this->get_logger(), "Deserializing CUDA engine...");
        engine_ = runtime_->deserializeCudaEngine(engine_data.data(), size);
        if (!engine_)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to deserialize CUDA engine");
            return false;
        }
        // RCLCPP_INFO(this->get_logger(), "Engine deserialized successfully!");

        // Create execution context
        // RCLCPP_INFO(this->get_logger(), "Creating execution context...");
        context_ = engine_->createExecutionContext();
        if (!context_)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to create execution context");
            return false;
        }
        // RCLCPP_INFO(this->get_logger(), "Execution context created successfully!");

        // Get tensor information (but don't allocate memory yet)
        int num_io_tensors = engine_->getNbIOTensors();
        // RCLCPP_INFO(this->get_logger(), "Engine has %d IO tensors", num_io_tensors);

        if (num_io_tensors < 2)
        {
            RCLCPP_ERROR(this->get_logger(), "Engine doesn't have enough IO tensors (expected 2, got %d)", num_io_tensors);
            return false;
        }

        input_tensor_name_ = engine_->getIOTensorName(0);
        output_tensor_name_ = engine_->getIOTensorName(1);
        // RCLCPP_INFO(this->get_logger(), "Input tensor: %s", input_tensor_name_.c_str());
        // RCLCPP_INFO(this->get_logger(), "Output tensor: %s", output_tensor_name_.c_str());

        // Get tensor dimensions and log them in detail
        nvinfer1::Dims input_dims = engine_->getTensorShape(input_tensor_name_.c_str());
        nvinfer1::Dims output_dims = engine_->getTensorShape(output_tensor_name_.c_str());

        // RCLCPP_INFO(this->get_logger(), "Input tensor dimensions: %d", input_dims.nbDims);
        for (int i = 0; i < input_dims.nbDims; ++i)
        {
            // RCLCPP_INFO(this->get_logger(), "  Input dim[%d] = %ld", i, input_dims.d[i]);
        }

        // RCLCPP_INFO(this->get_logger(), "Output tensor dimensions: %d", output_dims.nbDims);
        for (int i = 0; i < output_dims.nbDims; ++i)
        {
            // RCLCPP_INFO(this->get_logger(), "  Output dim[%d] = %ld", i, output_dims.d[i]);
        }

        // Verify expected input format [1, 3, 640, 640]
        if (input_dims.nbDims == 4 && input_dims.d[0] == 1 && input_dims.d[1] == 3)
        {
            input_width_ = input_dims.d[3];
            input_height_ = input_dims.d[2];
            // RCLCPP_INFO(this->get_logger(), "Engine expects input size: %dx%d", input_width_, input_height_);
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Unexpected input tensor format!");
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

        // RCLCPP_INFO(this->get_logger(), "Input size: %d, Output size: %d", input_size_, output_size_);

        // Step 7: Allocate GPU and CPU memory
        // RCLCPP_INFO(this->get_logger(), "Allocating GPU memory...");
        cudaError_t cuda_status;

        cuda_status = cudaMalloc(&gpu_input_buffer_, input_size_ * sizeof(float));
        if (cuda_status != cudaSuccess)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to allocate GPU input buffer: %s", cudaGetErrorString(cuda_status));
            return false;
        }
        // RCLCPP_INFO(this->get_logger(), "GPU input buffer allocated (%d floats)", input_size_);

        cuda_status = cudaMalloc(&gpu_output_buffer_, output_size_ * sizeof(float));
        if (cuda_status != cudaSuccess)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to allocate GPU output buffer: %s", cudaGetErrorString(cuda_status));
            cudaFree(gpu_input_buffer_);
            return false;
        }
        // RCLCPP_INFO(this->get_logger(), "GPU output buffer allocated (%d floats)", output_size_);

        // Allocate CPU memory
        // CLCPP_INFO(this->get_logger(), "Allocating CPU memory...");
        try
        {
            cpu_input_buffer_ = new float[input_size_];
            cpu_output_buffer_ = new float[output_size_];
            // RCLCPP_INFO(this->get_logger(), "CPU buffers allocated successfully");
        }
        catch (const std::bad_alloc &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to allocate CPU buffers: %s", e.what());
            cudaFree(gpu_input_buffer_);
            cudaFree(gpu_output_buffer_);
            return false;
        }

        // RCLCPP_INFO(this->get_logger(), "TensorRT engine setup completed with memory allocation");

        return true;
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Exception in load_engine: %s", e.what());
        return false;
    }
    catch (...)
    {
        RCLCPP_ERROR(this->get_logger(), "Unknown exception in load_engine");
        return false;
    }
}

bool PedestrianFusionNode::do_inference(const cv::Mat &image, std::vector<vision_msgs::msg::Detection2D> &detections)
{
    if (!context_ || !cpu_input_buffer_ || !cpu_output_buffer_)
    {
        RCLCPP_WARN(this->get_logger(), "TensorRT not properly initialized - skipping inference");
        detections.clear();
        return true;
    }

    // RCLCPP_INFO(this->get_logger(), "=== INFERENCE DEBUG: Starting inference on image %dx%d ===", image.cols, image.rows);

    try
    {
        // Step 8a: Preprocess image
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Starting image preprocessing...");
        preprocess_image(image, cpu_input_buffer_);
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Image preprocessing completed");

        // Step 8b: Copy input data to GPU
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Copying %d floats to GPU...", input_size_);
        cudaError_t cuda_status = cudaMemcpy(gpu_input_buffer_, cpu_input_buffer_, input_size_ * sizeof(float), cudaMemcpyHostToDevice);
        if (cuda_status != cudaSuccess)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to copy input data to GPU: %s", cudaGetErrorString(cuda_status));
            return false;
        }
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: GPU input copy completed");

        // Step 8c: Set tensor addresses for TensorRT 10
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Setting input tensor address for '%s'...", input_tensor_name_.c_str());
        if (!context_->setTensorAddress(input_tensor_name_.c_str(), gpu_input_buffer_))
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to set input tensor address");
            return false;
        }
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Input tensor address set");

        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Setting output tensor address for '%s'...", output_tensor_name_.c_str());
        if (!context_->setTensorAddress(output_tensor_name_.c_str(), gpu_output_buffer_))
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to set output tensor address");
            return false;
        }
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Output tensor address set");

        // Step 8d: Check for dynamic shapes and set them if needed
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Checking for dynamic shapes...");
        nvinfer1::Dims input_dims = engine_->getTensorShape(input_tensor_name_.c_str());
        bool has_dynamic_shapes = false;
        for (int i = 0; i < input_dims.nbDims; ++i)
        {
            if (input_dims.d[i] == -1)
            {
                has_dynamic_shapes = true;
                RCLCPP_WARN(this->get_logger(), "Dynamic shape detected at dimension %d", i);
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
                RCLCPP_ERROR(this->get_logger(), "Failed to set input shape");
                return false;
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
            RCLCPP_ERROR(this->get_logger(), "Failed to create CUDA stream: %s", cudaGetErrorString(cuda_status));
            return false;
        }
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: CUDA stream created successfully");

        // Validate context state before inference
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Validating execution context...");
        if (!context_->allInputDimensionsSpecified())
        {
            RCLCPP_ERROR(this->get_logger(), "Not all input dimensions are specified");
            cudaStreamDestroy(stream);
            return false;
        }
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: All input dimensions specified - context valid");

        // Try legacy executeV2 method for better compatibility with TensorRT 10.3
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: *** TRYING LEGACY executeV2 METHOD - CRITICAL POINT ***");

        // Prepare bindings array for executeV2
        void *bindings[2];
        bindings[0] = gpu_input_buffer_;  // input tensor
        bindings[1] = gpu_output_buffer_; // output tensor

        bool status = context_->executeV2(bindings);
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: executeV2 returned: %s", status ? "SUCCESS" : "FAILURE");

        if (!status)
        {
            RCLCPP_ERROR(this->get_logger(), "Legacy executeV2 inference execution failed");
            cudaStreamDestroy(stream);
            return false;
        }

        // Step 8f: Synchronize to ensure completion
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Synchronizing CUDA stream...");
        cuda_status = cudaStreamSynchronize(stream);
        if (cuda_status != cudaSuccess)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to synchronize CUDA stream: %s", cudaGetErrorString(cuda_status));
            cudaStreamDestroy(stream);
            return false;
        }
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: CUDA stream synchronized");

        // Clean up stream
        cudaStreamDestroy(stream);

        // Step 8g: Copy output data to CPU
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Copying %d floats from GPU...", output_size_);
        cuda_status = cudaMemcpy(cpu_output_buffer_, gpu_output_buffer_, output_size_ * sizeof(float), cudaMemcpyDeviceToHost);
        if (cuda_status != cudaSuccess)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to copy output data from GPU: %s", cudaGetErrorString(cuda_status));
            return false;
        }
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: GPU output copy completed");

        // Step 8h: Post-process detections
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Starting postprocessing...");
        postprocess_detections(cpu_output_buffer_, detections, image.cols, image.rows);
        // RCLCPP_INFO(this->get_logger(), "INFERENCE DEBUG: Postprocessing completed");

        // RCLCPP_INFO(this->get_logger(), "=== INFERENCE DEBUG: Completed successfully, found %zu person detections ===", detections.size());

        return true;
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Exception during inference: %s", e.what());
        return false;
    }
    catch (...)
    {
        RCLCPP_ERROR(this->get_logger(), "Unknown exception during inference");
        return false;
    }
}

// Image preprocessing for YOLOv8
void PedestrianFusionNode::preprocess_image(const cv::Mat &image, float *input_data)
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

// YOLOv11 postprocessing with person filtering
void PedestrianFusionNode::postprocess_detections(float *output_data, std::vector<vision_msgs::msg::Detection2D> &detections, int img_width, int img_height)
{
    detections.clear();

    // YOLOv8 output format: [1, 84, 8400] where 84 = 4 (bbox) + 80 (classes)
    int num_classes = 80;
    int num_detections = 8400; // Standard YOLOv8 detection count

    if (output_size_ != num_detections * (4 + num_classes))
    {
        RCLCPP_WARN(this->get_logger(), "Unexpected output size: %d, expected: %d",
                    output_size_, num_detections * (4 + num_classes));
        num_detections = output_size_ / (4 + num_classes);
    }

    // RCLCPP_DEBUG(this->get_logger(), "Processing %d potential detections", num_detections);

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

    // RCLCPP_INFO(this->get_logger(), "Post-processing complete: %d total above threshold, %d persons, %zu final detections",
    //             total_above_threshold, person_count, detections.size());
}

// LiDAR scan processing for leg detection using DBSCAN
void PedestrianFusionNode::lidar_scan_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr &scan_msg)
{
    // RCLCPP_INFO(this->get_logger(), "Received LiDAR scan with %zu points", scan_msg->ranges.size());
    
    try
    {
        auto start_time = std::chrono::high_resolution_clock::now();

        sensor_msgs::msg::LaserScan filtered_scan_ = *scan_msg;
        const double angle_range = M_PI; // 180 degrees
        for (size_t i = 0; i < filtered_scan_.ranges.size(); ++i)
        {
            if(i<270 || i>810)
            {
                filtered_scan_.ranges[i] = 0.0;
                filtered_scan_.intensities[i] = 0.0;
            }
        }

        latest_scan_ = filtered_scan_;

        auto filtered_scan_ptr = std::make_shared<sensor_msgs::msg::LaserScan>(filtered_scan_);
        // Detect legs from the laser scan using DBSCAN
        std::vector<geometry_msgs::msg::Point> leg_detections = detect_legs_from_scan(filtered_scan_ptr);
        current_lidar_detections_ = leg_detections;

        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

        // RCLCPP_INFO(this->get_logger(), "DBSCAN detected %zu leg clusters in %ld ms",
        //              leg_detections.size(), duration.count());

        // Trigger sensor fusion if we have both camera and LiDAR data
        associate_detections();
        update_pedestrian_tracks();
        predict_trajectories();
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Exception in LiDAR callback: %s", e.what());
    }
}

// Detect leg-like patterns from laser scan data
std::vector<geometry_msgs::msg::Point> PedestrianFusionNode::detect_legs_from_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr &scan)
{
    std::vector<geometry_msgs::msg::Point> leg_positions;
    std::vector<geometry_msgs::msg::Point> valid_points;

    // Convert laser scan to Cartesian points
    for (size_t i = 0; i < scan->ranges.size(); ++i)
    {
        float range = scan->ranges[i];

        // Filter out invalid readings
        if (range >= scan->range_min && range <= scan->range_max && std::isfinite(range))
        {
            float angle = scan->angle_min + i * scan->angle_increment;

            geometry_msgs::msg::Point point;
            point.x = range * cos(angle);
            point.y = range * sin(angle);
            point.z = 0.0; // 2D LiDAR

            // Only consider points within reasonable pedestrian detection range
            if (range <= 10.0 && range >= 0.1)
            { // 10m max range, 10cm min range
                valid_points.push_back(point);
            }
        }
    }

    if (valid_points.empty())
    {
        return leg_positions;
    }

    // Cluster nearby points using DBSCAN
    std::vector<geometry_msgs::msg::Point> clustered_points = dbscan_cluster_points(valid_points);

    return clustered_points;
}

// DBSCAN clustering algorithm for leg detection
std::vector<geometry_msgs::msg::Point> PedestrianFusionNode::dbscan_cluster_points(const std::vector<geometry_msgs::msg::Point> &points)
{
    std::vector<geometry_msgs::msg::Point> leg_centroids;

    if (points.empty())
    {
        return leg_centroids;
    }

    // Run DBSCAN clustering
    std::vector<std::vector<int>> clusters = dbscan(points, dbscan_eps_, dbscan_min_points_);

    // RCLCPP_INFO(this->get_logger(), "DBSCAN found %zu clusters from %zu points", clusters.size(), points.size());

    // Process each cluster
    for (const auto &cluster_indices : clusters)
    {
        if (cluster_indices.empty())
            continue;

        // Build cluster points
        std::vector<geometry_msgs::msg::Point> cluster_points;
        for (int idx : cluster_indices)
        {
            cluster_points.push_back(points[idx]);
        }

        // Check if cluster could represent a leg
        if (is_leg_cluster(cluster_points))
        {
            geometry_msgs::msg::Point centroid = cluster_centroid(cluster_points);
            leg_centroids.push_back(centroid);
            // RCLCPP_INFO(this->get_logger(), "Valid leg cluster found at (%.2f, %.2f) with %zu points",
            // centroid.x, centroid.y, cluster_points.size());
        }
    }

    return leg_centroids;
}

// DBSCAN algorithm implementation
std::vector<std::vector<int>> PedestrianFusionNode::dbscan(const std::vector<geometry_msgs::msg::Point> &points, double eps, int min_points)
{
    std::vector<std::vector<int>> clusters;
    std::vector<bool> visited(points.size(), false);
    std::vector<bool> clustered(points.size(), false);

    for (size_t i = 0; i < points.size(); ++i)
    {
        if (visited[i])
            continue;

        visited[i] = true;

        // Find neighbors within eps distance
        std::vector<int> neighbors = region_query(points, i, eps);

        // If not enough neighbors, mark as noise
        if (static_cast<int>(neighbors.size()) < min_points)
        {
            continue; // Point is noise
        }

        // Create new cluster
        std::vector<int> cluster;
        cluster.push_back(i);
        clustered[i] = true;

        // Expand cluster
        for (size_t j = 0; j < neighbors.size(); ++j)
        {
            int neighbor_idx = neighbors[j];

            if (!visited[neighbor_idx])
            {
                visited[neighbor_idx] = true;

                // Find neighbors of this neighbor
                std::vector<int> neighbor_neighbors = region_query(points, neighbor_idx, eps);

                // If enough neighbors, merge with current neighbors
                if (static_cast<int>(neighbor_neighbors.size()) >= min_points)
                {
                    neighbors.insert(neighbors.end(), neighbor_neighbors.begin(), neighbor_neighbors.end());
                }
            }

            // If not yet clustered, add to current cluster
            if (!clustered[neighbor_idx])
            {
                cluster.push_back(neighbor_idx);
                clustered[neighbor_idx] = true;
            }
        }

        if (!cluster.empty())
        {
            clusters.push_back(cluster);
        }
    }

    return clusters;
}

// Find all points within eps distance of a given point
std::vector<int> PedestrianFusionNode::region_query(const std::vector<geometry_msgs::msg::Point> &points, int point_idx, double eps)
{
    std::vector<int> neighbors;

    for (size_t i = 0; i < points.size(); ++i)
    {
        if (i == static_cast<size_t>(point_idx))
            continue;

        double dist = calculate_distance_2d(points[point_idx], points[i]);
        if (dist <= eps)
        {
            neighbors.push_back(i);
        }
    }

    return neighbors;
}

// Check if a cluster of points could represent a leg
bool PedestrianFusionNode::is_leg_cluster(const std::vector<geometry_msgs::msg::Point> &cluster)
{
    if (cluster.size() < 2)
        return false; // Need at least 2 points

    // Calculate cluster statistics
    double max_dist = 0.0;
    double min_x = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest();
    double min_y = std::numeric_limits<double>::max();
    double max_y = std::numeric_limits<double>::lowest();

    // Find bounding box and maximum internal distance
    for (size_t i = 0; i < cluster.size(); ++i)
    {
        min_x = std::min(min_x, cluster[i].x);
        max_x = std::max(max_x, cluster[i].x);
        min_y = std::min(min_y, cluster[i].y);
        max_y = std::max(max_y, cluster[i].y);

        for (size_t j = i + 1; j < cluster.size(); ++j)
        {
            double dist = calculate_distance_2d(cluster[i], cluster[j]);
            max_dist = std::max(max_dist, dist);
        }
    }

    // Check cluster size constraints
    double width = max_x - min_x;
    double height = max_y - min_y;
    double cluster_diameter = std::max(width, height);

    // Leg should be roughly circular and within size limits
    bool size_valid = (cluster_diameter >= leg_diameter_min_ && cluster_diameter <= leg_diameter_max_);

    // Check aspect ratio - legs should be roughly circular, not elongated
    double aspect_ratio = (height > 0) ? width / height : 1.0;
    bool aspect_valid = (aspect_ratio > 0.3 && aspect_ratio < 3.0); // Allow some elongation

    // Check point density - leg should have reasonable point density
    double cluster_area = width * height;
    double point_density = (cluster_area > 0) ? cluster.size() / cluster_area : 0.0;
    bool density_valid = (point_density > 5.0); // At least 5 points per square meter

    // Check distance from robot - legs should be within reasonable range
    geometry_msgs::msg::Point centroid = cluster_centroid(cluster);
    double distance_from_origin = sqrt(centroid.x * centroid.x + centroid.y * centroid.y);
    bool distance_valid = (distance_from_origin > 0.3 && distance_from_origin < 8.0); // 30cm to 8m

    return size_valid && aspect_valid && density_valid && distance_valid;
}

// Calculate centroid of a cluster
geometry_msgs::msg::Point PedestrianFusionNode::cluster_centroid(const std::vector<geometry_msgs::msg::Point> &cluster)
{
    geometry_msgs::msg::Point centroid;
    centroid.x = centroid.y = centroid.z = 0.0;

    for (const auto &point : cluster)
    {
        centroid.x += point.x;
        centroid.y += point.y;
        centroid.z += point.z;
    }

    if (!cluster.empty())
    {
        centroid.x /= cluster.size();
        centroid.y /= cluster.size();
        centroid.z /= cluster.size();
    }

    return centroid;
}

// Associate camera and LiDAR detections
void PedestrianFusionNode::associate_detections()
{
    double current_time = this->now().seconds();

    // Association threshold for existing tracks
    const double association_threshold = 2.0; // meters

    // First pass: try to associate with existing tracks
    std::vector<bool> camera_matched(current_camera_detections_.size(), false);
    std::vector<bool> track_matched(fused_detections_.size(), false);

    for (size_t cam_idx = 0; cam_idx < current_camera_detections_.size(); ++cam_idx)
    {
        if (camera_matched[cam_idx])
            continue;

        const auto &cam_detection = current_camera_detections_[cam_idx];
        double estimated_distance = estimate_distance_from_bbox(cam_detection);
        geometry_msgs::msg::Point cam_point = transform_camera_to_base_link(cam_detection, estimated_distance);
        cam_point.z = 0.0;

        double best_distance = association_threshold;
        int best_track_idx = -1;

        // Find closest existing track
        for (size_t track_idx = 0; track_idx < fused_detections_.size(); ++track_idx)
        {
            if (track_matched[track_idx])
                continue;

            auto &track = fused_detections_[track_idx];

            // Use EKF predicted position for association
            geometry_msgs::msg::Point predicted_pos;
            if (track.ekf_initialized)
            {
                // Predict to current time
                double dt = current_time - track.last_update_time;
                track.ekf.predict(dt);
                predicted_pos = track.ekf.getPosition();
            }
            else
            {
                predicted_pos = track.pose.position;
            }

            double distance = calculate_distance_2d(cam_point, predicted_pos);
            if (distance < best_distance)
            {
                best_distance = distance;
                best_track_idx = track_idx;
            }
        }

        if (best_track_idx >= 0)
        {
            // Associate camera detection with this track
            auto &track = fused_detections_[best_track_idx];

            // Camera measurement noise, higher uncertainty than LiDAR
            Eigen::Matrix2d R_camera;
            R_camera.setZero();
            R_camera(0, 0) = 0.5; // 50cm std dev in x
            R_camera(1, 1) = 0.5; // 50cm std dev in y

            // Update EKF with new measurement
            if (!track.ekf_initialized)
            {
                track.ekf.initialize(cam_point, current_time);
                track.ekf_initialized = true;
            }
            else
            {
                double dt = current_time - track.last_update_time;
                track.ekf.predict(dt);
                track.ekf.updateCamera(cam_point, R_camera);
            }

            // Try to associate with LiDAR
            double min_lidar_distance = 1.0; // meters
            int best_lidar_idx = -1;

            for (size_t lidar_idx = 0; lidar_idx < current_lidar_detections_.size(); ++lidar_idx)
            {
                geometry_msgs::msg::Point lidar_point = transform_lidar_to_base_link(current_lidar_detections_[lidar_idx]);
                lidar_point.z = 0.0;

                double lidar_distance = calculate_distance_2d(track.ekf.getPosition(), lidar_point);
                if (lidar_distance < min_lidar_distance)
                {
                    min_lidar_distance = lidar_distance;
                    best_lidar_idx = lidar_idx;
                }
            }

            if (best_lidar_idx >= 0)
            {
                // Update with LiDAR measurement, more accurate
                geometry_msgs::msg::Point lidar_point = transform_lidar_to_base_link(current_lidar_detections_[best_lidar_idx]);
                lidar_point.z = 0.0;

                Eigen::Matrix2d R_lidar;
                R_lidar.setZero();
                R_lidar(0, 0) = 0.1; // 10cm std dev in x
                R_lidar(1, 1) = 0.1; // 10cm std dev in y

                // Update EKF with LiDAR measurement
                track.ekf.updateLidar(lidar_point, R_lidar);
                track.has_lidar_detection = true;

                // RCLCPP_DEBUG(this->get_logger(), "Also associated LiDAR detection with track %d at distance %.2f m",
                //              track.track_id, min_lidar_distance);
            }

            // Update track with EKF estimates
            track.pose.position = track.ekf.getPosition();
            track.velocity = track.ekf.getVelocity();
            track.confidence = cam_detection.results.empty() ? 0.5f : cam_detection.results[0].hypothesis.score;
            track.has_camera_detection = true;
            track.timestamp = this->now();
            track.last_update_time = current_time;

            camera_matched[cam_idx] = true;
            track_matched[best_track_idx] = true;

            // RCLCPP_DEBUG(this->get_logger(), "Associated camera detection %zu with existing track %d at distance %.2f m",
            //              cam_idx, track.track_id, best_distance);
        }
    }

    // Create new tracks for unmatched camera detections
    for (size_t cam_idx = 0; cam_idx < current_camera_detections_.size(); ++cam_idx)
    {
        if (camera_matched[cam_idx])
            continue;

        const auto &cam_detection = current_camera_detections_[cam_idx];

        FusedDetection new_track;
        new_track.track_id = next_track_id_++;
        new_track.has_camera_detection = true;
        new_track.has_lidar_detection = false;
        new_track.confidence = cam_detection.results.empty() ? 0.5f : cam_detection.results[0].hypothesis.score;
        new_track.timestamp = this->now();
        new_track.last_update_time = current_time;

        double estimated_distance = estimate_distance_from_bbox(cam_detection);
        geometry_msgs::msg::Point cam_point = transform_camera_to_base_link(cam_detection, estimated_distance);
        cam_point.z = 0.0;

        new_track.ekf.initialize(cam_point, current_time);
        new_track.ekf_initialized = true;
        new_track.pose.position = cam_point;
        new_track.velocity = geometry_msgs::msg::Vector3();

        fused_detections_.push_back(new_track);
    }

    // Remove old tracks that haven't been updated
    auto current_ros_time = this->now();
    fused_detections_.erase(
        std::remove_if(fused_detections_.begin(), fused_detections_.end(),
                       [this, current_ros_time](const FusedDetection &detection)
                       {
                           double age = (current_ros_time - detection.timestamp).seconds();
                           return age > track_timeout_;
                       }),
        fused_detections_.end());

    // RCLCPP_INFO(this->get_logger(), "EKF tracking: %zu active tracks", fused_detections_.size());
}

// Transform camera detection to base_link coordinates using TF2
geometry_msgs::msg::Point PedestrianFusionNode::transform_camera_to_base_link(const vision_msgs::msg::Detection2D &detection, double estimated_distance)
{
    geometry_msgs::msg::Point point;

    try
    {
        // DEBUG: Log frame names being used
        std::string target_frame = "base_link";
        std::string source_frame = "camera_link";

        // RCLCPP_INFO(this->get_logger(), "DEBUG: Transform lookup - source: '%s', target: '%s'",
        //             source_frame.c_str(), target_frame.c_str());

        if (source_frame.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "ERROR: Source frame is empty!");
            return point;
        }

        if (target_frame.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "ERROR: Target frame is empty!");
            return point;
        }

        // Get transform from camera frame to base_link
        geometry_msgs::msg::TransformStamped transform_stamped;
        transform_stamped = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);

        // Create a point in camera frame
        geometry_msgs::msg::PointStamped camera_point;
        camera_point.header.frame_id = "camera_link";
        camera_point.header.stamp = this->now();

        // Convert pixel coordinates to camera coordinates
        double pixel_x = detection.bbox.center.position.x;
        double pixel_y = detection.bbox.center.position.y;

        // Convert pixel coordinates to normalized coordinates
        double norm_x = (pixel_x - cx_) / fx_;
        double norm_y = (pixel_y - cy_) / fy_;

        // Project to 3D using estimated distance (X=forward, Y=left/right, Z=up/down)
        camera_point.point.x = estimated_distance;           // Forward = positive X
        camera_point.point.y = -norm_x * estimated_distance; // Left = positive Y (negative because right in image = negative Y)
        camera_point.point.z = -norm_y * estimated_distance; // Up = positive Z (negative because down in image = negative Z)

        // Transform to base_link frame
        geometry_msgs::msg::PointStamped base_link_point;
        tf2::doTransform(camera_point, base_link_point, transform_stamped);

        point = base_link_point.point;

        // RCLCPP_INFO(this->get_logger(), "Detection: pixel(%.1f,%.1f) -> norm(%.3f,%.3f) -> camera(%.2f,%.2f,%.2f) -> base_link(%.2f,%.2f,%.2f)",
        //             pixel_x, pixel_y, norm_x, norm_y,
        //             camera_point.point.x, camera_point.point.y, camera_point.point.z,
        //             point.x, point.y, point.z);
    }
    catch (tf2::TransformException &ex)
    {
        RCLCPP_WARN(this->get_logger(), "Could not transform camera to base_link: %s", ex.what());

        // Fallback to simple projection if transform fails
        double pixel_x = detection.bbox.center.position.x;
        double pixel_y = detection.bbox.center.position.y;

        double norm_x = (pixel_x - cx_) / fx_;
        double norm_y = (pixel_y - cy_) / fy_;

        // Use X=forward, Y=left/right, Z=up/down convention
        point.x = estimated_distance;           // Forward
        point.y = -norm_x * estimated_distance; // Left/right
        point.z = -norm_y * estimated_distance; // Up/down
    }

    return point;
}

// Transform LiDAR point to base_link coordinates using TF2
geometry_msgs::msg::Point PedestrianFusionNode::transform_lidar_to_base_link(const geometry_msgs::msg::Point &lidar_point)
{
    geometry_msgs::msg::Point point;

    try
    {
        // Get transform from laser frame to base_link
        geometry_msgs::msg::TransformStamped transform_stamped;
        transform_stamped = tf_buffer_->lookupTransform("base_link", "laser_frame", tf2::TimePointZero);

        // Create a point in laser frame
        geometry_msgs::msg::PointStamped laser_point;
        laser_point.header.frame_id = "laser_frame";
        laser_point.header.stamp = this->now();
        laser_point.point = lidar_point;

        // Transform to base_link frame
        geometry_msgs::msg::PointStamped base_link_point;
        tf2::doTransform(laser_point, base_link_point, transform_stamped);

        point = base_link_point.point;

        // RCLCPP_DEBUG(this->get_logger(), "Transformed LiDAR point (%.2f, %.2f, %.2f) to base_link (%.2f, %.2f, %.2f)",
        //              lidar_point.x, lidar_point.y, lidar_point.z,
        //              point.x, point.y, point.z);
    }
    catch (tf2::TransformException &ex)
    {
        RCLCPP_WARN(this->get_logger(), "Could not transform LiDAR to base_link: %s", ex.what());

        // Fallback - assume LiDAR is already in base_link frame
        point = lidar_point;
    }

    return point;
}

// Estimate distance from camera based on bounding box size
double PedestrianFusionNode::estimate_distance_from_bbox(const vision_msgs::msg::Detection2D &detection)
{
    // Assume average person height is 1.7m and use bounding box height to estimate distance
    const double avg_person_height = 1.7; // meters
    const double min_distance = 0.5;      // minimum reasonable distance
    const double max_distance = 10.0;     // maximum reasonable distance

    double bbox_height_pixels = detection.bbox.size_y;

    // RCLCPP_INFO(this->get_logger(), "BBox height: %.1f pixels", bbox_height_pixels);

    if (bbox_height_pixels <= 0)
    {
        return 2.0; // fallback distance
    }

    // Simple pinhole camera model: distance = (focal_length * real_height) / pixel_height
    double estimated_distance = (fy_ * avg_person_height) / bbox_height_pixels;

    // Clamp to reasonable range
    estimated_distance = std::max(min_distance, std::min(max_distance, estimated_distance));

    // RCLCPP_INFO(this->get_logger(), "Estimated distance %.2f m from bbox height %.1f pixels",
    //             estimated_distance, bbox_height_pixels);

    return estimated_distance;
}

// Calculate 2D distance between two points
double PedestrianFusionNode::calculate_distance_2d(const geometry_msgs::msg::Point &p1, const geometry_msgs::msg::Point &p2)
{
    double dx = p1.x - p2.x;
    double dy = p1.y - p2.y;
    return sqrt(dx * dx + dy * dy);
}

// Update pedestrian tracks with current detections
void PedestrianFusionNode::update_pedestrian_tracks()
{
    auto current_time = this->now();

    // Update trajectory history and calculate velocities for each fused detection
    for (auto &detection : fused_detections_)
    {
        // Add current position to trajectory history
        detection.trajectory.push_back(detection.pose);
        detection.timestamp = current_time;

        // Limit trajectory history to last 10 positions (for memory efficiency)
        if (detection.trajectory.size() > 10)
        {
            detection.trajectory.erase(detection.trajectory.begin());
        }

        // Calculate velocity if we have at least 2 positions
        if (detection.trajectory.size() >= 2)
        {
            auto &current_pos = detection.trajectory.back();
            auto &previous_pos = detection.trajectory[detection.trajectory.size() - 2];

            // Assume 100ms between trajectory points (adjust based on your update rate)
            double dt = 0.1; // seconds

            detection.velocity.x = (current_pos.position.x - previous_pos.position.x) / dt;
            detection.velocity.y = (current_pos.position.y - previous_pos.position.y) / dt;
            detection.velocity.z = 0.0;

            // Apply simple smoothing filter to reduce noise
            static const double alpha = 0.3; // Smoothing factor
            if (detection.trajectory.size() >= 3)
            {
                auto &prev_prev_pos = detection.trajectory[detection.trajectory.size() - 3];
                double prev_vx = (previous_pos.position.x - prev_prev_pos.position.x) / dt;
                double prev_vy = (previous_pos.position.y - prev_prev_pos.position.y) / dt;
                double prev_vz = 0.0;

                detection.velocity.x = alpha * detection.velocity.x + (1.0 - alpha) * prev_vx;
                detection.velocity.y = alpha * detection.velocity.y + (1.0 - alpha) * prev_vy;
                detection.velocity.z = 0.0;
            }
        }
        else
        {
            // Initialize velocity to zero for new tracks
            detection.velocity.x = 0.0;
            detection.velocity.y = 0.0;
            detection.velocity.z = 0.0;
        }
    }

    // Publish current fused detections as tracks
    geometry_msgs::msg::PoseArray tracks_msg;
    tracks_msg.header.frame_id = "base_link";
    tracks_msg.header.stamp = current_time;

    for (const auto &detection : fused_detections_)
    {
        tracks_msg.poses.push_back(detection.pose);
    }

    pedestrian_tracks_pub_->publish(tracks_msg);
    // RCLCPP_INFO(this->get_logger(), "Published %zu pedestrian tracks", tracks_msg.poses.size());
}

// Predict pedestrian trajectories
void PedestrianFusionNode::predict_trajectories()
{
    // Use calculated velocities for trajectory prediction
    geometry_msgs::msg::PoseArray trajectories_msg;
    trajectories_msg.header.frame_id = "base_link";
    trajectories_msg.header.stamp = this->now();

    for (const auto &detection : fused_detections_)
    {
        // Predict multiple future positions (0.5s, 1.0s, 1.5s ahead)
        std::vector<double> prediction_times = {0.5, 1.0, 1.5};

        for (double t : prediction_times)
        {
            geometry_msgs::msg::Pose future_pose = detection.pose;

            // Apply constant velocity model
            future_pose.position.x += detection.velocity.x * t;
            future_pose.position.y += detection.velocity.y * t;
            future_pose.position.z += 0.0;

            // Add some uncertainty bounds (not visualized, but available for planning)
            trajectories_msg.poses.push_back(future_pose);
        }
    }

    predicted_trajectories_pub_->publish(trajectories_msg);
    // RCLCPP_INFO(this->get_logger(), "Published %zu trajectory predictions for %zu tracks",
    //             trajectories_msg.poses.size(), fused_detections_.size());
}

// Draw bounding boxes and scores on image
void PedestrianFusionNode::draw_detections(cv::Mat &image, const std::vector<vision_msgs::msg::Detection2D> &detections)
{
    for (const auto &detection : detections)
    {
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
        if (!detection.results.empty())
        {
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

    // Draw trajectory arrows for fused detections (once, after all bounding boxes)
    draw_trajectory_arrows(image);
}

// Project 3D world point to 2D image coordinates
cv::Point2f PedestrianFusionNode::project_to_image(const geometry_msgs::msg::Point &world_point)
{
    try
    {
        // DEBUG: Log frame names
        std::string target_frame = "camera_link";
        std::string source_frame = "base_link";

        // RCLCPP_INFO(this->get_logger(), "DEBUG: project_to_image - source: '%s', target: '%s'",
        //             source_frame.c_str(), target_frame.c_str());

        geometry_msgs::msg::TransformStamped transform = tf_buffer_->lookupTransform(
            target_frame, source_frame, tf2::TimePointZero);

        // Create a point in base_link frame
        geometry_msgs::msg::PointStamped base_link_point;
        base_link_point.header.frame_id = "base_link";
        base_link_point.header.stamp = this->now();
        base_link_point.point = world_point;

        // Transform to camera_link frame using tf2
        geometry_msgs::msg::PointStamped camera_point;
        tf2::doTransform(base_link_point, camera_point, transform);

        // RCLCPP_INFO(this->get_logger(), "Projection: base_link(%.2f,%.2f,%.2f) -> camera_link(%.2f,%.2f,%.2f)",
        //             world_point.x, world_point.y, world_point.z,
        //             camera_point.point.x, camera_point.point.y, camera_point.point.z);

        // Apply camera intrinsics to project to image coordinates
        // Camera frame: X=forward, Y=left/right, Z=up/down
        if (camera_point.point.x > 0.1)
        {                                                                                             // Avoid division by zero and behind camera (X=forward)
            float u = static_cast<float>((-camera_point.point.y * fx_ / camera_point.point.x) + cx_); // Y=left/right maps to u
            float v = static_cast<float>((-camera_point.point.z * fy_ / camera_point.point.x) + cy_); // Z=up/down maps to v

            // RCLCPP_INFO(this->get_logger(), "Camera intrinsics: fx=%.1f, fy=%.1f, cx=%.1f, cy=%.1f -> pixel(%.1f,%.1f)",
            //             fx_, fy_, cx_, cy_, u, v);

            return cv::Point2f(u, v);
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Point behind camera: x=%.2f", camera_point.point.x);
        }
    }
    catch (tf2::TransformException &ex)
    {
        RCLCPP_WARN(this->get_logger(), "Transform exception in project_to_image: %s", ex.what());
    }

    return cv::Point2f(-1, -1); // Invalid point
}

// Draw trajectory arrows showing predicted movement direction and speed
void PedestrianFusionNode::draw_trajectory_arrows(cv::Mat &image)
{
    // RCLCPP_INFO(this->get_logger(), "Drawing trajectory arrows for %zu fused detections", fused_detections_.size());

    for (const auto &detection : fused_detections_)
    {
        // Project current position to image coordinates
        cv::Point2f current_pos = project_to_image(detection.pose.position);

        // RCLCPP_INFO(this->get_logger(), "Detection position: (%.2f, %.2f, %.2f) -> image: (%.1f, %.1f)",
        //             detection.pose.position.x, detection.pose.position.y, detection.pose.position.z,
        //             current_pos.x, current_pos.y);

        // Skip if projection failed or point is outside image
        if (current_pos.x < 0 || current_pos.y < 0 ||
            current_pos.x >= image.cols || current_pos.y >= image.rows)
        {
            // RCLCPP_WARN(this->get_logger(), "Skipping arrow - projection failed or outside image bounds");
            continue;
        }

        // Calculate speed (magnitude of velocity vector)
        double speed = sqrt(detection.velocity.x * detection.velocity.x +
                            detection.velocity.y * detection.velocity.y +
                            detection.velocity.z * detection.velocity.z);

        // RCLCPP_INFO(this->get_logger(), "Velocity: (%.2f, %.2f, %.2f), Speed: %.2f m/s",
        //             detection.velocity.x, detection.velocity.y, detection.velocity.z, speed);

        // Skip if speed is too low (stationary) - temporarily disabled for testing
        // if (speed < 0.01)
        // { // Very low threshold for testing
        //     //RCLCPP_INFO(this->get_logger(), "Low speed detected (%.3f m/s), creating default arrow", speed);

        //     // Create a default forward arrow for testing
        //     geometry_msgs::msg::Point future_pos;
        //     future_pos.x = detection.pose.position.x + 1.0; // 1 meter forward
        //     future_pos.y = detection.pose.position.y;
        //     future_pos.z = detection.pose.position.z;

        //     // Project future position to image coordinates
        //     cv::Point2f future_image_pos = project_to_image(future_pos);

        //     // RCLCPP_INFO(this->get_logger(), "Default future position: (%.2f, %.2f, %.2f) -> image: (%.1f, %.1f)",
        //     //             future_pos.x, future_pos.y, future_pos.z,
        //     //             future_image_pos.x, future_image_pos.y);

        //     // Skip if future projection failed
        //     if (future_image_pos.x < 0 || future_image_pos.y < 0)
        //     {
        //         RCLCPP_WARN(this->get_logger(), "Skipping default arrow - future projection failed");
        //         continue;
        //     }

        //     // Draw simple default arrow
        //     cv::Point2f direction = future_image_pos - current_pos;
        //     double length = sqrt(direction.x * direction.x + direction.y * direction.y);

        //     if (length < 20)
        //     {
        //         // Ensure minimum visible length
        //         direction.x = 50; // Default horizontal arrow
        //         direction.y = 0;
        //     }

        //     cv::Point2f arrow_end = current_pos + direction;
        //     arrow_end.x = std::max(0.0f, std::min(arrow_end.x, static_cast<float>(image.cols - 1)));
        //     arrow_end.y = std::max(0.0f, std::min(arrow_end.y, static_cast<float>(image.rows - 1)));

        //     // Draw arrow line (red color for default arrow)
        //     cv::arrowedLine(image, current_pos, arrow_end, cv::Scalar(0, 0, 255), 3, 8, 0, 0.3);

        //     // Draw text
        //     std::string speed_text = "static";
        //     cv::Point text_pos(static_cast<int>(current_pos.x + 10), static_cast<int>(current_pos.y - 10));
        //     text_pos.x = std::max(0, std::min(text_pos.x, image.cols - 80));
        //     text_pos.y = std::max(15, std::min(text_pos.y, image.rows - 5));
        //     cv::putText(image, speed_text, text_pos, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 2);

        //     RCLCPP_INFO(this->get_logger(), "Drew default arrow for static detection");
        //     continue;
        // }

        // Calculate future position based on velocity (1 second prediction)
        geometry_msgs::msg::Point future_pos;
        future_pos.x = detection.pose.position.x + detection.velocity.x;
        future_pos.y = detection.pose.position.y + detection.velocity.y;
        future_pos.z = detection.pose.position.z + detection.velocity.z;

        // Project future position to image coordinates
        cv::Point2f future_image_pos = project_to_image(future_pos);

        // RCLCPP_INFO(this->get_logger(), "Future position: (%.2f, %.2f, %.2f) -> image: (%.1f, %.1f)",
        //             future_pos.x, future_pos.y, future_pos.z,
        //             future_image_pos.x, future_image_pos.y);

        // Alternative: Draw arrow directly from velocity vector to avoid coordinate transformation issues
        // Use the velocity components to determine arrow direction in image space
        cv::Point2f velocity_direction;

        // For camera coordinates (X=forward, Y=left/right, Z=up/down):
        // - If velocity.x > 0 (moving forward), arrow should point away from camera (down in image for typical mounting)
        // - If velocity.y > 0 (moving left), arrow should point left in image
        // - We need to flip Y because image Y increases downward

        // Map 3D velocity to 2D image direction
        // Since we're looking at a person from the front/side, we mainly care about X (forward/back) and Y (left/right)
        velocity_direction.x = detection.velocity.y * 100;  // Left/right movement maps to horizontal in image
        velocity_direction.y = -detection.velocity.x * 100; // Forward movement maps to vertical in image (negative because Y increases down)

        // RCLCPP_INFO(this->get_logger(), "Velocity direction in image: (%.1f, %.1f)",
        //             velocity_direction.x, velocity_direction.y);

        // Scale by speed for arrow length
        double arrow_scale = 50.0; // pixels per m/s
        velocity_direction.x *= speed * arrow_scale / 100.0;
        velocity_direction.y *= speed * arrow_scale / 100.0;

        // Calculate arrow end point
        cv::Point2f arrow_end = current_pos + velocity_direction;

        // If the direct velocity mapping fails, try using the projected future position
        if (future_image_pos.x >= 0 && future_image_pos.y >= 0)
        {
            cv::Point2f proj_direction = future_image_pos - current_pos;
            double proj_length = sqrt(proj_direction.x * proj_direction.x + proj_direction.y * proj_direction.y);

            // RCLCPP_INFO(this->get_logger(), "Projected direction: (%.1f, %.1f), length: %.1f",
            //             proj_direction.x, proj_direction.y, proj_length);

            // Use projected direction if it's reasonable
            if (proj_length > 5.0 && proj_length < 200.0)
            {
                arrow_end = current_pos + proj_direction;
                // RCLCPP_INFO(this->get_logger(), "Using projected future position for arrow");
            }
            else
            {
                // RCLCPP_INFO(this->get_logger(), "Using direct velocity mapping for arrow");
            }
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Future projection failed, using direct velocity mapping");
        }

        // Clamp arrow end to image bounds
        arrow_end.x = std::max(0.0f, std::min(arrow_end.x, static_cast<float>(image.cols - 1)));
        arrow_end.y = std::max(0.0f, std::min(arrow_end.y, static_cast<float>(image.rows - 1)));

        // Calculate final arrow direction and length for display
        cv::Point2f final_direction = arrow_end - current_pos;
        double final_length = sqrt(final_direction.x * final_direction.x + final_direction.y * final_direction.y);

        // RCLCPP_INFO(this->get_logger(), "Drawing arrow from (%.1f, %.1f) to (%.1f, %.1f), length: %.1f",
        //             current_pos.x, current_pos.y, arrow_end.x, arrow_end.y, final_length);

        // Only draw if arrow has reasonable length
        if (final_length > 5.0)
        {
            // Draw arrow line (blue color for trajectory)
            cv::arrowedLine(image, current_pos, arrow_end, cv::Scalar(255, 0, 0), 3, 8, 0, 0.3);

            // Draw speed text near the arrow
            std::string speed_text = std::to_string(speed).substr(0, 4) + " m/s";
            cv::Point text_pos(static_cast<int>(current_pos.x + 10), static_cast<int>(current_pos.y - 10));

            // Ensure text position is within image bounds
            text_pos.x = std::max(0, std::min(text_pos.x, image.cols - 80));
            text_pos.y = std::max(15, std::min(text_pos.y, image.rows - 5));

            cv::putText(image, speed_text, text_pos,
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 0), 2);

            // RCLCPP_INFO(this->get_logger(), "Successfully drew trajectory arrow!");
        }
        else
        {
            // RCLCPP_WARN(this->get_logger(), "Skipping arrow - final length too short: %.1f", final_length);
        }
    }
}

void PedestrianFusionNode::cmd_vel_callback(const geometry_msgs::msg::Twist::ConstSharedPtr &msg)
{
    desired_cmd_vel_ = *msg;
}

void PedestrianFusionNode::vehicle_state_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr &msg)
{
    // Update current vehicle state from the message
    current_vehicle_state_.position = msg->pose.pose.position;

    // Extract heading from quaternion
    auto q = msg->pose.pose.orientation;
    current_vehicle_state_.heading = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

    // NOTE: may need to sub to a seperate velocity or estimate from pose
    current_vehicle_state_.speed = std::sqrt(current_vehicle_state_.velocity.x * current_vehicle_state_.velocity.x +
                                             current_vehicle_state_.velocity.y * current_vehicle_state_.velocity.y);
}

std::vector<AvoidanceZone> PedestrianFusionNode::createAvoidanceZones()
{
    std::vector<AvoidanceZone> zones;

    for (const auto &detection : fused_detections_)
    {
        AvoidanceZone zone;
        zone.center = detection.pose.position;
        zone.velocity = detection.velocity;

        // Adaptive radius based on pedestrian speed and confidence
        double base_radius = 1.0; // Base radius in meters
        double speed = std::sqrt(detection.velocity.x * detection.velocity.x + detection.velocity.y * detection.velocity.y);
        zone.radius = base_radius + 0.5 * speed; // Increase radius with speed

        // Urgency based on distance and confidence
        double distance = std::sqrt(
            std::pow(current_vehicle_state_.position.x - detection.pose.position.x, 2) +
            std::pow(current_vehicle_state_.position.y - detection.pose.position.y, 2));

        zone.urgency = detection.confidence * std::exp(-distance / 5.0); // More urgent if closer and higher confidence

        zones.push_back(zone);
    }
    return zones;
}
void PedestrianFusionNode::avoidance_timer_callback()
{
    if (!avoidance_enabled_)
    {
        safe_cmd_vel_pub_->publish(desired_cmd_vel_);
        return;
    }

    // Create avoidance zones from current detections
    auto avoidance_zones = createAvoidanceZones();

    // Compute safe command
    auto safe_cmd = avoidance_system_->computeAvoidanceCommand(current_vehicle_state_, desired_cmd_vel_, avoidance_zones);

    // Publish safe command
    safe_cmd_vel_pub_->publish(safe_cmd);

    // Check for emergency stop
    bool emergency = avoidance_system_->isEmergencyStop(current_vehicle_state_, avoidance_zones);

    // If emergency stop is triggered during waypoint navigation, pause navigation
    if (emergency && waypoint_nav_active_)
    {
        RCLCPP_WARN(this->get_logger(), "Emergency stop triggered, pausing waypoint navigation");
        cancel_navigation(); // Use custom cancel method instead of nav_commander_->cancelTask()
        publish_nav_status("EMERGENCY_STOP");
    }

    // Publish emergency status
    std_msgs::msg::Bool emergency_msg;
    emergency_msg.data = emergency;
    emergency_stop_pub_->publish(emergency_msg);

    // Create and publish visualization
    auto predicted_trajectory = avoidance_system_->predictVehicleTrajectory(current_vehicle_state_, safe_cmd, 3.0);
    auto viz_markers = avoidance_system_->createVisualizationMarkers(avoidance_zones, predicted_trajectory);
    avoidance_viz_pub_->publish(viz_markers);

     RCLCPP_INFO(this->get_logger(), "Avoidance: %zu zones, Emergency: %s, Nav Active: %s, Linear: %.2f, Angular: %.2f",
                  avoidance_zones.size(), emergency ? "YES" : "NO", waypoint_nav_active_ ? "YES" : "NO",
                  safe_cmd.linear.x, safe_cmd.angular.z);
}

void PedestrianFusionNode::waypoint_callback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg)
{
    RCLCPP_INFO(this->get_logger(), "===WAYPOINT CALLBACK===");
    RCLCPP_INFO(this->get_logger(), "Received waypoint at (%.2f, %.2f)", msg->pose.position.x, msg->pose.position.y);

    RCLCPP_INFO(this->get_logger(), "Current waypoint nav active: %s", waypoint_nav_active_ ? "YES" : "NO");
    RCLCPP_INFO(this->get_logger(), "Current waypoint size: %zu", waypoints_.size());
    RCLCPP_INFO(this->get_logger(), "Current waypoint index: %d", current_waypoint_index_);

    geometry_msgs::msg::PoseStamped corrected_waypoint = *msg;
    if (corrected_waypoint.header.frame_id.empty())
    {
        corrected_waypoint.header.frame_id = "map"; // Default to map frame if not specified
        RCLCPP_WARN(this->get_logger(), "Waypoint frame_id was empty, defaulting to 'map'");
    }
    corrected_waypoint.header.stamp = this->now(); // Use current time

    waypoints_.clear();
    waypoints_.push_back(corrected_waypoint);
    current_waypoint_index_ = 0;

    if (!waypoint_nav_active_)
    {
        RCLCPP_INFO(this->get_logger(), "Starting waypoint navigation");
        start_waypoint_navigation();
    }
    else
    {
        RCLCPP_INFO(this->get_logger(), "Waypoint navigation already active, added to queue");
    }

    publish_waypoint_path();
    RCLCPP_INFO(this->get_logger(), "===WAYPOINT CALLBACK COMPLETE===");
}

void PedestrianFusionNode::waypoint_path_callback(const nav_msgs::msg::Path::ConstSharedPtr &msg)
{
    RCLCPP_INFO(this->get_logger(), "Received waypoint path with %zu poses", msg->poses.size());

    // Clear existing waypoints and add new ones
    waypoints_.clear();
    waypoints_ = msg->poses;
    current_waypoint_index_ = 0;

    // start navigation if theres waypoints
    if (!waypoints_.empty())
    {
        start_waypoint_navigation();
    }

    publish_waypoint_path();
}

void PedestrianFusionNode::nav_status_callback(const action_msgs::msg::GoalStatusArray::ConstSharedPtr &msg)
{
    RCLCPP_INFO(this->get_logger(), "=== NAV STATUS CALLBACK ===");
    RCLCPP_INFO(this->get_logger(), "Received status array with %zu goals", msg->status_list.size());
    RCLCPP_INFO(this->get_logger(), "Current waypoint_nav_active_: %s", waypoint_nav_active_ ? "true" : "false");
    if (msg->status_list.empty() || !waypoint_nav_active_)
    {
        RCLCPP_WARN(this->get_logger(), "Empty status list received");
        return;
    }

    if (!waypoint_nav_active_)
    {
        RCLCPP_INFO(this->get_logger(), "Waypoint navigation not active, ignoring status");
        return;
    }

    auto status = msg->status_list.back().status;
    RCLCPP_INFO(this->get_logger(), "Current waypoint index: %d / %zu", current_waypoint_index_, waypoints_.size());
    RCLCPP_INFO(this->get_logger(), "Navigation status: %d", status);

    switch (status)
    {
    case action_msgs::msg::GoalStatus::STATUS_SUCCEEDED:
        RCLCPP_INFO(this->get_logger(), "Waypoint %d reached", current_waypoint_index_);
        current_waypoint_index_++;

        if (current_waypoint_index_ < waypoints_.size())
        {
            navigate_to_next_waypoint();
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "All waypoints reached");
            waypoint_nav_active_ = false;
            publish_nav_status("COMPLETED");
        }
        break;

    case action_msgs::msg::GoalStatus::STATUS_ABORTED:
        RCLCPP_WARN(this->get_logger(), "Navigation to waypoint %d aborted", current_waypoint_index_);
        publish_nav_status("ABORTED");
        break;

    case action_msgs::msg::GoalStatus::STATUS_CANCELED:
        RCLCPP_WARN(this->get_logger(), "Navigation to waypoint %d canceled", current_waypoint_index_);
        waypoint_nav_active_ = false;
        publish_nav_status("CANCELED");
        break;

    case action_msgs::msg::GoalStatus::STATUS_EXECUTING:
        publish_nav_status("NAVIGATING");
        break;
    }
}

void PedestrianFusionNode::start_waypoint_navigation()
{
    RCLCPP_INFO(this->get_logger(), "=== START WAYPOINT NAVIGATION ===");
    if (waypoints_.empty())
    {
        RCLCPP_WARN(this->get_logger(), "No waypoints to navigate to");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Starting waypoint navigation with %zu waypoints", waypoints_.size());

    // Check if action client is ready
    if (!navigate_action_client_->action_server_is_ready())
    {
        RCLCPP_ERROR(this->get_logger(), "Navigation action server not available");

        // Try to wait
        if (navigate_action_client_->wait_for_action_server(std::chrono::seconds(10)))
        {
            RCLCPP_INFO(this->get_logger(), "Navigation action server is now available");
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to connect to navigation action server");
            return;
        }
    }
    else
    {
        RCLCPP_INFO(this->get_logger(), "Navigation action server is available");
    }

    waypoint_nav_active_ = true;
    current_waypoint_index_ = 0;

    RCLCPP_INFO(this->get_logger(), "Calling navigate_to_next_waypoint()");
    navigate_to_next_waypoint();
    RCLCPP_INFO(this->get_logger(), "=== START WAYPOINT NAVIGATION COMPLETE ===");
}

void PedestrianFusionNode::navigate_to_waypoint(const geometry_msgs::msg::PoseStamped &waypoint)
{
    RCLCPP_INFO(this->get_logger(), "=== NAVIGATE TO WAYPOINT ===");
    RCLCPP_INFO(this->get_logger(), "Target: (%.2f, %.2f) in frame: %s",
                waypoint.pose.position.x, waypoint.pose.position.y, waypoint.header.frame_id.c_str());

    if (!navigate_action_client_->action_server_is_ready())
    {
        RCLCPP_ERROR(this->get_logger(), "Navigation action server not available");
        return;
    }

    // Ensure waypoint has proper frame_id and timestamp
    geometry_msgs::msg::PoseStamped goal_waypoint = waypoint;
    if (goal_waypoint.header.frame_id.empty())
    {
        goal_waypoint.header.frame_id = "map";
        RCLCPP_WARN(this->get_logger(), "Goal had empty frame_id, setting to 'map'");
    }
    goal_waypoint.header.stamp = this->now();

    RCLCPP_INFO(this->get_logger(), "Sending navigation goal to (%.2f, %.2f) in frame: %s",
                goal_waypoint.pose.position.x, goal_waypoint.pose.position.y, goal_waypoint.header.frame_id.c_str());

    auto goal_msg = nav2_msgs::action::NavigateToPose::Goal();
    goal_msg.pose = goal_waypoint;

    auto send_goal_options = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();

    send_goal_options.goal_response_callback = [this](NavigateGoalHandle::SharedPtr goal_handle)
    {
        if (!goal_handle)
        {
            RCLCPP_ERROR(this->get_logger(), "Navigation goal was rejected by server");
            waypoint_nav_active_ = false;
            publish_nav_status("GOAL_REJECTED");
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "Navigation goal accepted by server");
            current_goal_handle_ = goal_handle;
            waypoint_nav_active_ = true;
            publish_nav_status("GOAL_ACCEPTED");
        }
    };

    send_goal_options.result_callback = [this](const NavigateGoalHandle::WrappedResult &result)
    {
        switch (result.code)
        {
        case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(this->get_logger(), "Navigation SUCCEEDED");
            break;
        case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_ERROR(this->get_logger(), "Navigation ABORTED");
            break;
        case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_WARN(this->get_logger(), "Navigation CANCELED");
            break;
        default:
            RCLCPP_ERROR(this->get_logger(), "Navigation UNKNOWN result code: %d", static_cast<int>(result.code));
        }
        waypoint_nav_active_ = false;
        publish_nav_status("NAVIGATION_COMPLETE");
    };

    RCLCPP_INFO(this->get_logger(), "Sending goal to action server...");
    auto goal_future = navigate_action_client_->async_send_goal(goal_msg, send_goal_options);

    RCLCPP_INFO(this->get_logger(), "=== NAVIGATE TO WAYPOINT COMPLETE ===");
}

void PedestrianFusionNode::navigate_to_next_waypoint()
{
    if (current_waypoint_index_ >= waypoints_.size())
    {
        RCLCPP_INFO(this->get_logger(), "No more waypoints to navigate to");
        waypoint_nav_active_ = false;
        return;
    }

    auto &target_waypoint = waypoints_[current_waypoint_index_];
    RCLCPP_INFO(this->get_logger(), "Navigating to waypoint %zu at (%.2f, %.2f)", current_waypoint_index_, target_waypoint.pose.position.x, target_waypoint.pose.position.y);

    // Send goal to navigation stack
    navigate_to_waypoint(target_waypoint);
    last_waypoint_time_ = this->now();
    publish_nav_status("NAVIGATING_TO_WAYPOINT_" + std::to_string(current_waypoint_index_));
}

void PedestrianFusionNode::cancel_navigation()
{
    RCLCPP_INFO(this->get_logger(), "Cancelling current navigation goal");

    if (current_goal_handle_)
    {
        navigate_action_client_->async_cancel_goal(current_goal_handle_);
    }

    waypoint_nav_active_ = false;
    publish_nav_status("CANCELED");
}

void PedestrianFusionNode::waypoint_timer_callback()
{
    if (!waypoint_nav_active_)
    {
        return;
    }

    // Check for timeout (e.g., 120 seconds without reaching waypoint)
    auto current_time = this->now();
    auto elapsed = (current_time - last_waypoint_time_).seconds();

    if (elapsed > 300.0) // 5 minutes timeout
    {
        RCLCPP_WARN(this->get_logger(), "Waypoint navigation timeout, cancelling navigation");
        cancel_navigation();
        return;
    }

    // Publish navigation status
    if (waypoint_nav_active_)
    {
        std::string status_msg = "NAVIGATING: Waypoint " + std::to_string(current_waypoint_index_) + " of " + std::to_string(waypoints_.size()) + " (Elapsed: " + std::to_string(static_cast<int>(elapsed)) + "s)";
        publish_nav_status(status_msg);
    }
}

void PedestrianFusionNode::publish_nav_status(const std::string &status)
{
    std_msgs::msg::String status_msg;
    status_msg.data = status;
    nav_status_pub_->publish(status_msg);

    RCLCPP_INFO(this->get_logger(), "Navigation Status: %s", status.c_str());
}

void PedestrianFusionNode::publish_waypoint_path()
{
    nav_msgs::msg::Path path_msg;
    path_msg.header.frame_id = "map";
    path_msg.header.stamp = this->now();

    for (const auto &waypoint : waypoints_)
    {
        geometry_msgs::msg::PoseStamped pose_stamped = waypoint;
        pose_stamped.header.frame_id = "map";
        pose_stamped.header.stamp = this->now();
        path_msg.poses.push_back(pose_stamped);
    }

    waypoint_path_pub_->publish(path_msg);
    RCLCPP_INFO(this->get_logger(), "Published waypoint path with %zu waypoints", path_msg.poses.size());
}

void PedestrianFusionNode::publish_incremental_goal()
{
    RCLCPP_INFO(this->get_logger(), "=== PUBLISH INCREMENTAL GOAL ===");
    // Don't publish if already navigating to waypoint
    // Don't publish if emergency braking
    if (emergency_stop_active_)
    {
        RCLCPP_DEBUG(this->get_logger(), "Skipping incremental goal, emergency stop active");
        return;
    }
    
    if (latest_scan_.ranges.empty())
    {
        RCLCPP_WARN(this->get_logger(), "No laser scan data available for incremental goal");
        return;
    }

    if (pause_for_pedestrians())
    {
        RLCPP_INFO(this->get_logger(), "Pausing incremental goal due to nearby pedestrians");
        return;
    }

    if (waypoint_nav_active_)
    {
        RCLCPP_DEBUG(this->get_logger(), "Skipping incremental goal, navigation active");
        return;
    }

    auto best_direction = find_best_direction();
    if (best_direction.has_value())
    {
        RCLCPP_INFO(this->get_logger(), "Best direction found: %.2f degrees", best_direction.value());
        // Create goal pose in base_link frame first
        geometry_msgs::msg::PoseStamped goal;
        goal.header.frame_id = "base_link";
        goal.header.stamp = this->now();

        double angle = best_direction.value();
        goal.pose.position.x = incremental_goal_distance_ * cos(angle);
        goal.pose.position.y = incremental_goal_distance_ * sin(angle);
        goal.pose.position.z = 0.0;

        // Set orientation toward goal
        goal.pose.orientation.z = sin(angle / 2.0);
        goal.pose.orientation.w = cos(angle / 2.0);

        // Transform to map frame
        try
        {
            RCLCPP_INFO(this->get_logger(), "Transforming goal to map frame");
            auto transform = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero, tf2::durationFromSec(1.0));

            geometry_msgs::msg::PoseStamped map_goal;
            tf2::doTransform(goal, map_goal, transform);

            // Check if goal conflicts with pedestrian avoidance zones
            if (!goal_conflicts_with_pedestrians(map_goal))
            {
                // Create single waypoint and navigate
                waypoint_callback(std::make_shared<geometry_msgs::msg::PoseStamped>(map_goal));

                RCLCPP_INFO(this->get_logger(),
                            "Published incremental goal: angle=%.2f rad, distance=%.2f m -> map(%.2f, %.2f)",
                            angle, incremental_goal_distance_,
                            map_goal.pose.position.x, map_goal.pose.position.y);
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "Incremental goal conflicts with pedestrian avoidance zones, not publishing");
            }
        }
        catch (tf2::TransformException &ex)
        {
            RCLCPP_WARN(this->get_logger(), "Transform exception in publish_incremental_goal: %s", ex.what());
            return;
        }
    }
    else
    {
        RCLCPP_WARN(this->get_logger(), "No valid direction found for incremental goal");
    }
}

bool PedestrianFusionNode::pause_for_pedestrians()
{
    for (const auto &detection : fused_detections_)
    {
        double dx = detection.pose.center.x - current_vehicle_state_.position.x;
        double dy = detection.pose.center.y - current_vehicle_state_.position.y;
        double distance = std::sqrt(dx * dx + dy * dy);
        double speed = std::sqrt(detection.velocity.x * detection.velocity.x + detection.velocity.y * detection.velocity.y);

        // Pause if pedestrian is close and moving
        if (distance < safe_distance_ && speed > 0.2)
        {
            RCLCPP_WARN(this->get_logger(), "Pausing for pedestrian at (%.2f, %.2f), distance=%.2f m",
                        detection.pose.center.x, detection.pose.center.y, distance);
            return true;
        }
    }
    return false;
}

std::optional<double> PedestrianFusionNode::find_best_direction()
{
    if (latest_scan_.ranges.empty())
    {
        RCLCPP_WARN(this->get_logger(), "No laser scan data available");
        return std::nullopt;
    }

    // Parameters
    double best_angle = 0.0;
    double max_clearance = 0.0;
    bool found_valid_direction = false;

    // Check different angles within range
    for (size_t i = 0; i < latest_scan_.ranges.size(); ++i)
    {
        double angle = latest_scan_.angle_min + i * latest_scan_.angle_increment;

        // Only consider forward directions within range
        if (std::abs(angle) <= scan_angle_range_)
        {
            double range = latest_scan_.ranges[i];

            // Valid range and enough clearance
            if (range > incremental_goal_distance_ + 1.0 && range < latest_scan_.range_max)
            {
                // Calculate clearance in this direction
                double clearance = calculate_clearance_in_direction(angle);

                // Prefer forward direction
                double penalty = std::abs(angle) * 0.1;
                double weighted_clearance = clearance - penalty;

                if (weighted_clearance > max_clearance)
                {
                    max_clearance = weighted_clearance;
                    best_angle = angle;
                    found_valid_direction = true;
                }
            }
        }
    }
    return found_valid_direction ? std::optional<double>(best_angle) : std::nullopt;
}

double PedestrianFusionNode::calculate_clearance_in_direction(double angle)
{
    double min_clearance = std::numeric_limits<double>::max();
    double cone_half_angle = 0.3; // radians

    for (size_t i = 0; i < latest_scan_.ranges.size(); ++i)
    {
        double scan_angle = latest_scan_.angle_min + i * latest_scan_.angle_increment;

        if (std::abs(scan_angle - angle) <= cone_half_angle)
        {
            double range = latest_scan_.ranges[i];
            if (range > 0.1 && range < latest_scan_.range_max)
            {
                min_clearance = std::min(min_clearance, range);
            }
        }
    }
    return min_clearance == std::numeric_limits<double>::max() ? 0.0 : min_clearance;
}

bool PedestrianFusionNode::goal_conflicts_with_pedestrians(const geometry_msgs::msg::PoseStamped &goal)
{
    // Check if goal is too close to any detected pedestrians
    for (const auto &zone : avoidance_zones_)
    {
        double dx = goal.pose.position.x - zone.center.x;
        double dy = goal.pose.position.y - zone.center.y;
        double distance = std::sqrt(dx * dx + dy * dy);
        if (distance < safe_distance_ + 1.0)
        {
            RCLCPP_WARN(this->get_logger(), "Goal conflicts with pedestrian at (%.2f, %.2f)",
                        zone.center.x, zone.center.y);
            return true;
        }
    }
    return false;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    try
    {
        RCLCPP_INFO(rclcpp::get_logger("main"), "Creating PedestrianFusionNode...");
        auto node = std::make_shared<PedestrianFusionNode>();
        RCLCPP_INFO(rclcpp::get_logger("main"), "Node created successfully, starting spin...");
        rclcpp::spin(node);
        RCLCPP_INFO(rclcpp::get_logger("main"), "Spin completed, shutting down...");
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Exception in main: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    catch (...)
    {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Unknown exception in main");
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}