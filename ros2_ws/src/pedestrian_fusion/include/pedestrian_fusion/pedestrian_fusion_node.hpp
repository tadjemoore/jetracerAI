#pragma once

// Component includes
#include "pedestrian_fusion/pedestrian_ekf.hpp"
#include "pedestrian_fusion/pedestrian_avoidance.hpp"
#include "pedestrian_fusion/camera_detector.hpp"
#include "pedestrian_fusion/lidar_detector.hpp"
#include "pedestrian_fusion/fusion_tracker.hpp"
#include "pedestrian_fusion/visualizer.hpp"

// ROS includes
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <cv_bridge/cv_bridge.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class PedestrianFusionNode : public rclcpp::Node
{
public:
    PedestrianFusionNode();
    ~PedestrianFusionNode() = default;

private:
    // Callback methods
    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr &msg);
    void lidarCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr &msg);
    void cmdVelCallback(const geometry_msgs::msg::Twist::ConstSharedPtr &msg);
    void vehicleStateCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr &msg);
    void avoidanceTimerCallback();

    // Setup methods
    void loadParameters();
    void setupComponents();
    void setupPublishersAndSubscribers();

    // Processing pipeline
    void processDetections();
    void publishResults();

    // Component instances
    std::unique_ptr<CameraDetector> camera_detector_;
    std::unique_ptr<LidarDetector> lidar_detector_;
    std::unique_ptr<FusionTracker> tracker_;
    std::unique_ptr<Visualizer> visualizer_;
    std::unique_ptr<PedestrianAvoidance> avoidance_system_;
    
    // ROS communication
    // Subscribers
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_scan_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr vehicle_pose_sub_;
    
    // Publishers
    rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr detections_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_image_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr tracks_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pedestrian_tracks_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr predicted_trajectories_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr safe_cmd_vel_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr emergency_stop_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr avoidance_viz_pub_;
    
    // Timers
    rclcpp::TimerBase::SharedPtr avoidance_timer_;
    
    // TF
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    
    // Current data
    std::vector<vision_msgs::msg::Detection2D> current_camera_detections_;
    std::vector<geometry_msgs::msg::Point> current_lidar_detections_;
    VehicleState current_vehicle_state_;
    geometry_msgs::msg::Twist desired_cmd_vel_;
    
    // Parameter storage - STILL REQUIRED
    std::string engine_path_;
    double confidence_threshold_, nms_threshold_;
    double fx_, fy_, cx_, cy_;
    double dbscan_eps_;
    int dbscan_min_points_;
    double leg_diameter_min_, leg_diameter_max_;
    double association_threshold_, track_timeout_;
    bool avoidance_enabled_;
    double vehicle_max_speed_, avoidance_update_rate_;
    double safe_distance_, emergency_distance_, max_deceleration_, lateral_gain_;
};