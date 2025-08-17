#include "pedestrian_fusion/pedestrian_fusion_node.hpp"

//TODO: replace TODOs with actual implementations \
// and remove placeholder comment

PedestrianFusionNode::PedestrianFusionNode() : Node("pedestrian_fusion_node")
{
    RCLCPP_INFO(this->get_logger(), "Initializing pedestrian fusion node...");
    // camera intrinsics (example, replace with calibration)
    fx_ = 615.0;
    fy_ = 615.0;
    cx_ = 320.0;
    cy_ = 240.0;

    tf_buffer_=std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_=std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // subscribe to camera images
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/image_raw", 10,
        std::bind(&PedestrianFusionNode::image_callback, this, std::placeholders::_1));

    // subscribe to point cloud
    pc_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/lidar/points", 10,
        std::bind(&PedestrianFusionNode::lidar_callback, this, std::placeholders::_1));

    // subscribe to lidar scan
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&PedestrianFusionNode::scan_callback, this, std::placeholders::_1));
    
    // publisher for pedestrian
    pedestrian_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/pedestrian_states", 10);

    // point cloud publisher
    pc_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/scan_points", 10);

    // init jetson-inference detector
    detector_.reset(detectNet::Create("ssd-mobilenet-v2", 0.5f)); // Example threshold, adjust as needed
    if (!detector_)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize detectNet");
        throw std::runtime_error("Failed to initialize detectNet");
    }

    RCLCPP_INFO(this->get_logger(), "Pedestrian fusion node started");
}

void PedestrianFusionNode::scan_callback(
    const sensor_msgs::msg::LaserScan::ConstSharedPtr& scan_msg)
{
    RCLCPP_INFO(this->get_logger(), "Received laser scan message with %zu ranges", scan_msg->ranges.size());
    // Convert LaserScan to PointCloud2
    laser_geometry::LaserProjection projector;
    sensor_msgs::msg::PointCloud2 cloud_msg;
    projector.projectLaser(*scan_msg, cloud_msg);

    // publish and store
    pc_pub_->publish(cloud_msg); //NOTE: placeholder, replace with actual point cloud publisher
}
void PedestrianFusionNode::image_callback(
    const sensor_msgs::msg::Image::ConstSharedPtr& image_msg)
{
    RCLCPP_INFO(this->get_logger(), "Received image message (w=%u, h=%u)",
                image_msg->width, image_msg->height);
    // Convert ROS image to OpenCV format
    cv_bridge::CvImagePtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvCopy(image_msg, sensor_msgs::image_encodings::BGR8);
    } catch (cv_bridge::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    // convert opencv to cuda image for jetson-inference
    int width = cv_ptr->image.cols;
    int height = cv_ptr->image.rows;
    uchar3* cuda_image = nullptr;
    cudaMalloc((void**)&cuda_image, width * height * sizeof(uchar3));
    cudaMemcpy(cuda_image, cv_ptr->image.data, width * height * sizeof(uchar3), cudaMemcpyHostToDevice);

    // run detection
    detectNet::Detection* detections = nullptr;
    int num_detections = detector_->Detect(cuda_image, width, height, &detections, detectNet::OVERLAY_NONE);

    camera_detections_.clear();

    for(int i = 0; i < num_detections; ++i)
    {
        const auto& detection = detections[i];
        if (detection.ClassID == 1)
        {
            // compute center of box
            float u = (detection.Left + detection.Right) / 2.0f;
            float v = (detection.Top + detection.Bottom) / 2.0f;
            
            // Create a pose for the detected pedestrian
            geometry_msgs::msg::Pose pose;
            pose.position.x = u;
            pose.position.y = v;
            pose.position.z = 0.0; // Assuming ground level
            camera_detections_.push_back(pose);
        }
    }
    cudaFree(cuda_image); // Free CUDA memory
    fuse_results();
}

void PedestrianFusionNode::lidar_callback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& lidar_msg)
{
    RCLCPP_INFO(this->get_logger(), "Received lidar message with %zu points", lidar_msg->width * lidar_msg->height);
    // Convert PointCloud2 to PCL point cloud
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*lidar_msg, *cloud);

    run_lidar_inference(cloud);
    fuse_results();
}

void PedestrianFusionNode::run_lidar_inference(const pcl::PointCloud < pcl::PointXYZ>::Ptr &cloud)
{
    //TODO: load point pillars engine and inference
    // load lidar.engine once in constructor
    // convert PCL cloud to pillar input format
    // run TensorRT context enqueue
    // retrieve bounding boxes for pedestrians (x, y, z)

    // placeholder detection
    lidar_detections_.clear();
    geometry_msgs::msg::Pose pose;
    pose.position.x = 3.0; // Example x coordinate
    pose.position.y = 4.0; // Example y coordinate
    pose.position.z = 0.0; // Example z coordinate
    lidar_detections_.push_back(pose);
}

void PedestrianFusionNode::fuse_results()
{
    //TODO: add EKF
    geometry_msgs::msg::PoseArray poses;
    poses.header.stamp = this->now();
    poses.header.frame_id = "base_link";

    // placeholder, merge camera and lidar detections
    poses.poses.insert(poses.poses.end(), camera_detections_.begin(), camera_detections_.end());
    poses.poses.insert(poses.poses.end(), lidar_detections_.begin(), lidar_detections_.end());

    pedestrian_pub_->publish(poses);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PedestrianFusionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}