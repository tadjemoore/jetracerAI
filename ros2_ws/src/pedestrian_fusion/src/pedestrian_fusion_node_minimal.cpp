#include "pedestrian_fusion/pedestrian_fusion_node.hpp"

using namespace std::chrono_literals;

PedestrianFusionNode::PedestrianFusionNode() : Node("pedestrian_fusion_node")
{
    RCLCPP_INFO(this->get_logger(), "Initializing pedestrian fusion node (Step 5: Execution context test)...");
    
    // Step 2: Initialize TensorRT pointers and create runtime
    runtime_ = nullptr;
    engine_ = nullptr;
    context_ = nullptr;
    RCLCPP_INFO(this->get_logger(), "TensorRT pointers initialized to nullptr");
    
    // Step 3: Test engine file reading (but no deserialization)
    try {
        TrtLogger trt_logger;
        RCLCPP_INFO(this->get_logger(), "Creating TensorRT runtime...");
        runtime_ = nvinfer1::createInferRuntime(trt_logger);
        if (runtime_) {
            RCLCPP_INFO(this->get_logger(), "TensorRT runtime created successfully!");
            
            // Step 4: Try to deserialize the engine (this is where we expect the segfault)
            std::string engine_path = "/opt/jetson-inference/data/networks/yolov8/yolov8n_fp16.engine";
            RCLCPP_INFO(this->get_logger(), "Attempting to read engine file: %s", engine_path.c_str());
            
            std::ifstream file(engine_path, std::ios::binary);
            if (!file.good()) {
                RCLCPP_WARN(this->get_logger(), "Cannot read engine file: %s (this is expected if file doesn't exist)", engine_path.c_str());
            } else {
                file.seekg(0, std::ios::end);
                size_t size = file.tellg();
                file.seekg(0, std::ios::beg);
                
                std::vector<char> engine_data(size);
                file.read(engine_data.data(), size);
                file.close();
                RCLCPP_INFO(this->get_logger(), "Engine file read successfully (%zu bytes)", size);
                
                // Step 4: THIS IS THE CRITICAL TEST - engine deserialization
                RCLCPP_INFO(this->get_logger(), "Starting engine deserialization...");
                engine_ = runtime_->deserializeCudaEngine(engine_data.data(), size);
                if (engine_) {
                    RCLCPP_INFO(this->get_logger(), "Engine deserialized successfully!");
                    
                    // Step 5: Test execution context creation
                    RCLCPP_INFO(this->get_logger(), "Creating execution context...");
                    context_ = engine_->createExecutionContext();
                    if (context_) {
                        RCLCPP_INFO(this->get_logger(), "Execution context created successfully!");
                    } else {
                        RCLCPP_ERROR(this->get_logger(), "Execution context creation failed - returned null");
                    }
                } else {
                    RCLCPP_ERROR(this->get_logger(), "Engine deserialization failed - returned null");
                }
            }
            
        } else {
            RCLCPP_WARN(this->get_logger(), "TensorRT runtime creation returned null");
        }
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Exception creating TensorRT runtime: %s", e.what());
    } catch (...) {
        RCLCPP_ERROR(this->get_logger(), "Unknown exception creating TensorRT runtime");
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
    RCLCPP_INFO(this->get_logger(), "  - /detections (empty detections for testing)");

    RCLCPP_INFO(this->get_logger(), "Minimal pedestrian fusion node started");
}

PedestrianFusionNode::~PedestrianFusionNode()
{
    RCLCPP_INFO(this->get_logger(), "Node shutting down - Step 1 cleanup");
    
    // Step 1: Basic TensorRT cleanup (check for nullptr first)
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

void PedestrianFusionNode::image_callback(const sensor_msgs::msg::Image::ConstSharedPtr& msg)
{
    RCLCPP_INFO(this->get_logger(), "Received image %dx%d", msg->width, msg->height);
    
    try {
        // Convert ROS image to OpenCV Mat
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        cv::Mat image = cv_ptr->image;
        
        // Run minimal inference (just return empty detections)
        std::vector<vision_msgs::msg::Detection2D> detections;
        if (do_inference(image, detections)) {
            // Publish detections
            vision_msgs::msg::Detection2DArray detection_array;
            detection_array.header = msg->header;
            detection_array.detections = detections;
            detections_pub_->publish(detection_array);
            
            RCLCPP_INFO(this->get_logger(), "Published %zu detections (minimal mode)", detections.size());
        } else {
            RCLCPP_WARN(this->get_logger(), "Inference failed");
        }
    } catch (cv_bridge::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
    }
}

bool PedestrianFusionNode::do_inference(const cv::Mat& image, std::vector<vision_msgs::msg::Detection2D>& detections)
{
    RCLCPP_INFO(this->get_logger(), "Running minimal inference on image %dx%d", image.cols, image.rows);
    
    // Just return empty detections for testing
    detections.clear();
    
    RCLCPP_INFO(this->get_logger(), "Minimal inference completed, found %zu detections", detections.size());
    
    return true;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    
    try {
        RCLCPP_INFO(rclcpp::get_logger("main"), "Creating minimal PedestrianFusionNode...");
        auto node = std::make_shared<PedestrianFusionNode>();
        RCLCPP_INFO(rclcpp::get_logger("main"), "Minimal node created successfully, starting spin...");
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
