#ifndef PEDESTRIAN_AVOIDANCE_HPP
#define PEDESTRIAN_AVOIDANCE_HPP

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <std_msgs/msg/bool.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <Eigen/Dense>
#include <vector>

struct AvoidanceZone
{
    geometry_msgs::msg::Point center;
    double radius;
    double urgency; // Higher value indicates higher urgency to avoid
    geometry_msgs::msg::Vector3 velocity; // Velocity of the pedestrian
};

struct VehicleState
{
    geometry_msgs::msg::Point position;
    geometry_msgs::msg::Vector3 velocity;
    double heading; // In radians
    double speed; // m/s
};

class PedestrianAvoidance
{
public:
    PedestrianAvoidance();

    // Main avoidance computation function
    geometry_msgs::msg::Twist computeAvoidanceCommand(
        const VehicleState& vehicle_state,
        const geometry_msgs::msg::Twist& desired_cmd,
        const std::vector<AvoidanceZone>& pedestrian_zones);

    // Safety checks
    bool isEmergencyStop(const VehicleState& vehicle_state, const std::vector<AvoidanceZone>& pedestrian_zones, rclcpp::Logger logger = rclcpp::get_logger("PedestrianAvoidance"));

    // Trajectory prediction
    std::vector<geometry_msgs::msg::Point> predictVehicleTrajectory(
        const VehicleState& vehicle_state,
        const geometry_msgs::msg::Twist& cmd,
        double prediction_time,
        double time_step = 0.1);

    // Collision detection
    bool checkTrajectoryCollision(
        const std::vector<geometry_msgs::msg::Point>& trajectory,
        const std::vector<AvoidanceZone>& pedestrian_zones,
        double& collision_time);

    // Configuration
    void setParameters(double safe_distance, double emergency_distance, double max_deceleration, double lateral_gain);

    // Visualization
    visualization_msgs::msg::MarkerArray createVisualizationMarkers(
        const std::vector<AvoidanceZone>& zones,
        const std::vector<geometry_msgs::msg::Point>& trajectory
    );

private:

    // Parameters
    double safe_distance_; // Minimum safe distance to pedestrians
    double emergency_distance_; // Distance to trigger emergency stop
    double max_deceleration_; // Maximum deceleration for avoidance
    double lateral_avoidance_gain_; // Gain for lateral avoidance
    double prediction_horizon_; // Prediction horizon in seconds
    double vehicle_width_; // Vehicle width in meters
    double vehicle_length_; // Vehicle length in meters

    // Avoidance algorithms
    geometry_msgs::msg::Twist applyLongitudinalAvoidance(
        const VehicleState &vehicle_state,
        const geometry_msgs::msg::Twist &desired_cmd,
        const std::vector<AvoidanceZone> &zones);

    geometry_msgs::msg::Twist applyLateralAvoidance(
        const VehicleState &vehicle_state,
        const geometry_msgs::msg::Twist &cmd,
        const std::vector<AvoidanceZone> &zones);

    double calculateRepulsiveForce(const geometry_msgs::msg::Point &vehicle_pos,
                                    const AvoidanceZone &zone);

    double calculateTimeToCollision(const VehicleState &vehicle_state,
                                    const AvoidanceZone &zone);
    
    bool isInVehiclePath(const VehicleState& vehicle_state,
                         const AvoidanceZone& zone,
                         double path_width = 2.0);
};

#endif // PEDESTRIAN_AVOIDANCE_HPP

