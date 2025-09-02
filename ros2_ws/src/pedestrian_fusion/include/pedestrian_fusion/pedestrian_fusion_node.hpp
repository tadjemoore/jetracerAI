#pragma once

#include "pedestrian_fusion/pedestrian_ekf.hpp"
#include "pedestrian_fusion/pedestrian_avoidance.hpp"
#include <std_msgs/msg/bool.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>

// LiDAR processing includes
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/kdtree/kdtree.h>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <memory>
#include <vector>
#include <eigen3/Eigen/Dense>

// TensorRT includes (Step 1: Basic includes only)
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <fstream>
#include <iostream>

// Nav2 includes
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/follow_waypoints.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <action_msgs/msg/goal_status_array.hpp>

// Step 1: Add minimal TensorRT logger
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

class PedestrianFusionNode : public rclcpp::Node
{
public:
    PedestrianFusionNode();
    ~PedestrianFusionNode();

private:
    void camera_detections_callback(const vision_msgs::msg::Detection2DArray::ConstSharedPtr &detections_msg);
    void lidar_detections_callback(const vision_msgs::msg::Detection2DArray::ConstSharedPtr &detections_msg);
    void lidar_scan_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr &scan_msg);
    void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr &msg);
    void fuse_results();

    // Pedestrian avoidance methods
    void cmd_vel_callback(const geometry_msgs::msg::Twist::ConstSharedPtr &msg);
    void vehicle_state_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr &msg);
    std::vector<AvoidanceZone> createAvoidanceZones();
    void publishAvoidanceCommand(const geometry_msgs::msg::Twist &cmd);

    // LiDAR processing methods with DBSCAN
    std::vector<geometry_msgs::msg::Point> detect_legs_from_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr &scan);
    std::vector<geometry_msgs::msg::Point> dbscan_cluster_points(const std::vector<geometry_msgs::msg::Point> &points);
    std::vector<std::vector<int>> dbscan(const std::vector<geometry_msgs::msg::Point> &points, double eps, int min_points);
    std::vector<int> region_query(const std::vector<geometry_msgs::msg::Point> &points, int point_idx, double eps);
    bool is_leg_cluster(const std::vector<geometry_msgs::msg::Point> &cluster);
    geometry_msgs::msg::Point cluster_centroid(const std::vector<geometry_msgs::msg::Point> &cluster);

    // Sensor fusion methods
    void associate_detections();
    double calculate_distance_2d(const geometry_msgs::msg::Point &p1, const geometry_msgs::msg::Point &p2);
    geometry_msgs::msg::Point transform_camera_to_base_link(const vision_msgs::msg::Detection2D &detection, double estimated_distance);
    geometry_msgs::msg::Point transform_lidar_to_base_link(const geometry_msgs::msg::Point &lidar_point);
    double estimate_distance_from_bbox(const vision_msgs::msg::Detection2D &detection);

    // Trajectory prediction methods
    void update_pedestrian_tracks();
    void predict_trajectories();

    // TensorRT methods (Step 6: Add essential methods)
    bool load_engine(const std::string &engine_path);
    bool do_inference(const cv::Mat &image, std::vector<vision_msgs::msg::Detection2D> &detections);
    void preprocess_image(const cv::Mat &image, float *input_data);
    void postprocess_detections(float *output_data, std::vector<vision_msgs::msg::Detection2D> &detections, int img_width, int img_height);
    void draw_detections(cv::Mat &image, const std::vector<vision_msgs::msg::Detection2D> &detections);

    // Trajectory visualization methods
    void draw_trajectory_arrows(cv::Mat &image);
    cv::Point2f project_to_image(const geometry_msgs::msg::Point &world_point);

    // Waypoint navigation methods
    void waypoint_callback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg);
    void waypoint_path_callback(const nav_msgs::msg::Path::ConstSharedPtr& msg);
    void nav_status_callback(const action_msgs::msg::GoalStatusArray::ConstSharedPtr& msg);
    void start_waypoint_navigation();
    void navigate_to_next_waypoint();
    void navigate_to_waypoint(const geometry_msgs::msg::PoseStamped& waypoint);
    void cancel_navigation();
    bool is_goal_reached();
    void waypoint_timer_callback();
    void publish_nav_status(const std::string& status);
    void publish_waypoint_path();

    // Incremental goal methods
    void scan_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr& msg);
    void publish_incremental_goal();
    std::optional<double> find_best_direction();
    double calculate_clearance_in_direction(double angle);
    bool goal_conflicts_with_pedestrians(const geometry_msgs::msg::PoseStamped &goal);

    // Camera intrinsics
    double fx_, fy_, cx_, cy_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Navigation action client types
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using NavigateGoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    // Action client (replaces nav2_simple_commander)
    rclcpp_action::Client<NavigateToPose>::SharedPtr navigate_action_client_;

    // Waypoint navigation state
    std::vector<geometry_msgs::msg::PoseStamped> waypoints_;
    bool waypoint_nav_active_;
    size_t current_waypoint_index_;
    rclcpp::Time last_waypoint_time_;
    NavigateGoalHandle::SharedPtr current_goal_handle_;

    // Avoidance system
    std::unique_ptr<PedestrianAvoidance> avoidance_system_;

    // Subscribers
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_scan_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr vehicle_pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr waypoint_path_sub_;
    rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr nav_status_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    // Publishers
    rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr detections_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_image_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pedestrian_tracks_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr predicted_trajectories_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr safe_cmd_vel_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr emergency_stop_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr avoidance_viz_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr nav_status_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr waypoint_path_pub_;

    // Incremental goal publishing
    sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
    std::vector<AvoidanceZone> avoidance_zones_;

    // Vehicle state
    VehicleState current_vehicle_state_;
    geometry_msgs::msg::Twist desired_cmd_vel_;

    // Detection storage
    std::vector<vision_msgs::msg::Detection2D> current_camera_detections_;
    std::vector<geometry_msgs::msg::Point> current_lidar_detections_;

    // Fused detection structure
    struct FusedDetection
    {
        geometry_msgs::msg::Pose pose;
        geometry_msgs::msg::Vector3 velocity;
        float confidence;
        bool has_camera_detection;
        bool has_lidar_detection;
        rclcpp::Time timestamp;
        std::vector<geometry_msgs::msg::Pose> trajectory;

        // Add EKF for state estimation
        PedestrianEKF ekf;
        int track_id;
        double last_update_time;
        bool ekf_initialized;

        FusedDetection() : last_update_time(0.0), ekf_initialized(false) {}
    };
    std::vector<FusedDetection> fused_detections_;

    // LiDAR processing parameters
    double leg_diameter_min_;      // Minimum leg cluster diameter (meters)
    double leg_diameter_max_;      // Maximum leg cluster diameter (meters)
    double leg_separation_max_;    // Maximum distance between legs (meters)
    double association_threshold_; // Max distance for camera-LiDAR association

    // Trajectory tracking
    int next_track_id_;
    double track_timeout_; // Time before track is considered lost

    // TensorRT variables for inference
    nvinfer1::IRuntime *runtime_;
    nvinfer1::ICudaEngine *engine_;
    nvinfer1::IExecutionContext *context_;

    // Basic inference variables
    std::string input_tensor_name_;
    std::string output_tensor_name_;

    void *gpu_input_buffer_;
    void *gpu_output_buffer_;
    float *cpu_input_buffer_;
    float *cpu_output_buffer_;

    int input_size_;
    int output_size_;
    int input_width_;
    int input_height_;

    // Inference thresholds
    float confidence_threshold_;
    float nms_threshold_;

    // DBSCAN parameters for LiDAR clustering
    double dbscan_eps_;     // Maximum distance between points in a cluster
    int dbscan_min_points_; // Minimum points required to form a cluster

    // Avoidance Parameters
    bool avoidance_enabled_;
    double vehicle_max_speed_;
    double avoidance_update_rate_;
    double safe_distance_;

    // Incremental goal parameters
    double incremental_goal_distance_;
    double scan_angle_range_;
    bool incremental_goals_enabled_;
    double goal_publish_interval_;
    bool emergency_stop_active_;

    rclcpp::TimerBase::SharedPtr avoidance_timer_;
    rclcpp::TimerBase::SharedPtr waypoint_timer_;
    rclcpp::TimerBase::SharedPtr incremental_goal_timer_;

    void avoidance_timer_callback();
};