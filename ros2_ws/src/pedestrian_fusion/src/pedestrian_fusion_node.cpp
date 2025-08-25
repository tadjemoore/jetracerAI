#include "pedestrian_fusion/pedestrian_fusion_node.hpp"
#include <chrono>

using namespace std::chrono_literals;

PedestrianFusionNode::PedestrianFusionNode() : Node("pedestrian_fusion_node")
{
    //RCLCPP_INFO(this->get_logger(), "Initializing pedestrian fusion node (Step 8: Full inference test)...");
    // Initialize vehicle state
    current_vehicle_state_.position.x = 0.0;
    current_vehicle_state_.position.y = 0.0;
    current_vehicle_state_.velocity.x = 0.0;
    current_vehicle_state_.velocity.y = 0.0;
    current_vehicle_state_.heading = 0.0;
    current_vehicle_state_.speed = 0.0;

    loadParameters();

    // Initialize components
    camera_detector_ = std::make_unique<CameraDetector>();
    lidar_detector_ = std::make_unique<LidarDetector>();
    tracker_ = std::make_unique<FusionTracker>();
    visualizer_ = std::make_unique<Visualizer>();
    avoidance_system_ = std::make_unique<PedestrianAvoidance>();

    // Configure components
    setupComponents();

    // Load parameters and setup
    setupPublishersAndSubscribers();

    // Initialize TF
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    
    RCLCPP_INFO(this->get_logger(), "Pedestrian fusion node started");

    avoidance_system_->setParameters(safe_distance, emergency_distance, max_deceleration, lateral_gain);


    // Trajectory tracking
    next_track_id_ = 1;
    }
void PedestrianFusionNode::loadParameters()
{
    // TensorRT/Camera parameters
    engine_path_ = this->declare_parameter("engine_path", "/opt/jetson-inference/data/networks/yolo11/yolo11n.engine");
    confidence_threshold_ = this->declare_parameter<double>("confidence_threshold", 0.3);
    nms_threshold_ = this->declare_parameter<double>("nms_threshold", 0.4);

    // Camera intrinsics
    fx_ = this->declare_parameter<double>("fx", 615.0);
    fy_ = this->declare_parameter<double>("fy", 615.0);
    cx_ = this->declare_parameter<double>("cx", 320.0);
    cy_ = this->declare_parameter<double>("cy", 320.0);

    // Lidar detection parameters
    dbscan_eps_ = this->declare_parameter<double>("dbscan_eps", 0.25);  // meters
    dbscan_min_points_ = this->declare_parameter<int>("dbscan_min_points", 5);
    leg_diameter_min_ = this->declare_parameter<double>("leg_diameter_min", 0.05);
    leg_diameter_max_ = this->declare_parameter<double>("leg_diameter_max", 0.25);

    // Tracking parameters
    association_threshold_ = this->declare_parameter<double>("association_threshold", 1.0);
    track_timeout_ = this->declare_parameter<double>("track_timeout", 2.0);

    // Avoidance parameters
    avoidance_enabled_ = this->declare_parameter<bool>("avoidance_enabled", true);
    vehicle_max_speed_ = this->declare_parameter<double>("vehicle_max_speed", 2.0);          // m/s
    avoidance_update_rate_ = this->declare_parameter<double>("avoidance_update_rate", 20.0); // Hz
    safe_distance_ = this->declare_parameter<double>("safe_distance", 3.0);           // meters
    emergency_distance_ = this->declare_parameter<double>("emergency_distance", 1.0); // meters
    max_deceleration_ = this->declare_parameter<double>("max_deceleration", 4.0);     // m/s^2
    lateral_gain_ = this->declare_parameter<double>("lateral_avoidance_gain", 2.0);   // gain

    RCLCPP_INFO(this->get_logger(), "Parameters loaded successfully");
}

void PedestrianFusionNode::setupComponents()
{
   // Configure camera detector
   if (!engine_path_.empty())
   {
    if (camera_detector_->initialize(engine_path_))
    {
        RCLCPP_INFO(this->get_logger(), "TensorRT engine loaded successfully");
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load engine -- running without inference");
    }
   }

   camera_detector_->setThresholds(confidence_threshold_, nms_threshold_);
   lidar_detector_->setParameters(dbscan_eps_, dbscan_min_points_, leg_diameter_min_, leg_diameter_max_);
   tracker_->setParameters(association_threshold_, track_timeout_, fx_, fy_, cx_, cy_);

   visualizer_->setParameters(fx_, fy_, cx_, cy_);
   avoidance_system_->setParameters(safe_distance_, emergency_distance_, max_deceleration_, lateral_gain_);

   RCLCPP_INFO(this->get_logger(), "Components configured successfully");
}

void PedestrianFusionNode::setupPublishersAndSubscribers()
{
    // Subscribe to camera images for inference
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/image_raw", 10,
        std::bind(&PedestrianFusionNode::imageCallback, this, std::placeholders::_1));

    // Subscribe to LiDAR scans for leg detection
    lidar_scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&PedestrianFusionNode::lidarScanCallback, this, std::placeholders::_1));

    // Pedestrian avoidance subscriptions
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        std::bind(&PedestrianFusionNode::cmdVelCallback, this, std::placeholders::_1));
    vehicle_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/vehicle_pose", 10,
        std::bind(&PedestrianFusionNode::vehiclePoseCallback, this, std::placeholders::_1));

    // Detections publisher
    detections_pub_ = this->create_publisher<vision_msgs::msg::Detection2DArray>("/detections", rclcpp::QoS(10));
    annotated_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/annotated_image", rclcpp::QoS(10));
    pedestrian_tracks_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/pedestrian_tracks", rclcpp::QoS(10));
    predicted_trajectories_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/predicted_trajectories", rclcpp::QoS(10));

    // Pedestrian avoidance publishers
    safe_cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/safe_cmd_vel", rclcpp::QoS(10));
    emergency_stop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/emergency_stop", rclcpp::QoS(10));
    avoidance_viz_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/avoidance_visualization", rclcpp::QoS(10));

    // Avoidance timer
    if (avoidance_enabled_)
    {
        auto timer_period = std::chrono::milliseconds(static_cast<int>(1000.0 / avoidance_update_rate_));
        avoidance_timer_ = this->create_wall_timer(
            timer_period, std::bind(&PedestrianFusionNode::avoidanceTimerCallback, this));
    }
    else
    {
        RCLCPP_INFO(this->get_logger(), "Avoidance system disabled");
    }
}

void PedestrianFusionNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr &msg)
{
    // RCLCPP_INFO(this->get_logger(), "Received image %dx%d", msg->width, msg->height);

    try
    {
        // Convert ROS image to OpenCV Mat
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        cv::Mat image = cv_ptr->image;

        // Run inference
        std::vector<vision_msgs::msg::Detection2D> detections;
        if (camera_detector_->detect(image, detections))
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
            visualizer_->drawDetections(annotated_image, detections);

            // Convert back to ROS message and publish
            cv_bridge::CvImage annotated_cv_image;
            annotated_cv_image.header = msg->header;
            annotated_cv_image.encoding = sensor_msgs::image_encodings::BGR8;
            annotated_cv_image.image = annotated_image;
            annotated_image_pub_->publish(*annotated_cv_image.toImageMsg());

            // Process detections
            processDetections();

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

void PedestrianFusionNode::predictTrajectories()
{
    // Use calculated velocities for trajectory prediction
    geometry_msgs::msg::PoseArray trajectories_msg;
    trajectories_msg.header.stamp = this->now();
    trajectories_msg.header.frame_id = "base_link";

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
    RCLCPP_INFO(this->get_logger(), "Published %zu trajectory predictions for %zu tracks",
                trajectories_msg.poses.size(), fused_detections_.size());
}

void PedestrianFusionNode::lidarScanCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr &scan_msg)
{
    RCLCPP_DEBUG(this->get_logger(), "Received LiDAR scan with %zu points", scan_msg->ranges.size());

    try
    {
        current_lidar_detections_ = lidar_detection_->detectLegs(scan_msgs);
        processDetections();
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Exception in LiDAR callback: %s", e.what());
    }
}

void PedestrianFusionNode::processDetections()
{
    double current_time = this->now().seconds();
    tracker_->updateTracks(current_camera_detections_, current_lidar_detections_, current_time);
    tracker_->clearOldTracks(current_time);
    publishResults();
}

void PedestrianFusionNode::publishResults()
{
    // Get tracks from component
    const auto& tracks = tracker_->getTracks();

    // Publish pedestrian tracks
    geometry_msgs::msg::PoseArray tracks_msg;
    tracks_msg.header.stamp = this->now();
    tracks_msg.heaader.frame_id="base_link";

    for(const auto& track : tracks)
    {
        tracks_msg.poses.push_back(track.pose);
    }

    // Store for avoidance
    fused_detections_ = tracks;
}


void PedestrianFusionNode::cmdVelCallback(const geometry_msgs::msg::Twist::ConstSharedPtr& msg)
{
    desired_cmd_vel_ = *msg;  
}

void PedestrianFusionNode::vehicleStateCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr& msg)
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
void PedestrianFusionNode::avoidanceTimerCallback()
{
    if (!avoidance_enabled_) {
        safe_cmd_vel_pub_->publish(desired_cmd_vel_); // Fixed: use member variable
        return;
    }
    
    // Create avoidance zones from current detections
    auto avoidance_zones = createAvoidanceZones();
    
    // Compute safe command
    auto safe_cmd = avoidance_system_->computeAvoidanceCommand(current_vehicle_state_, desired_cmd_vel_, avoidance_zones);  // Fixed
    
    // Publish safe command
    safe_cmd_vel_pub_->publish(safe_cmd);
    
    // Check for emergency stop
    bool emergency = avoidance_system_->isEmergencyStop(current_vehicle_state_, avoidance_zones);
    
    // Publish emergency status
    std_msgs::msg::Bool emergency_msg;
    emergency_msg.data = emergency;
    emergency_stop_pub_->publish(emergency_msg);
    
    // Create and publish visualization
    auto predicted_trajectory = avoidance_system_->predictVehicleTrajectory(current_vehicle_state_, safe_cmd, 3.0); // 3 seconds ahead
    auto viz_markers = avoidance_system_->createVisualizationMarkers(avoidance_zones, predicted_trajectory);
    avoidance_viz_pub_->publish(viz_markers);
    
    RCLCPP_DEBUG(this->get_logger(), "Avoidance: %zu zones, Emergency: %s, Linear: %.2f, Angular: %.2f",
                 avoidance_zones.size(), emergency ? "YES" : "NO", safe_cmd.linear.x, safe_cmd.angular.z);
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