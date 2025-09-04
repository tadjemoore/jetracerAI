#include "pedestrian_fusion/pedestrian_avoidance.hpp"
#include <cmath>
#include <algorithm>
#include <limits>

PedestrianAvoidance::PedestrianAvoidance()
    : safe_distance_(3.0),          // Safe distance in meters
      emergency_distance_(1.5),     // Emergency distance in meters
      max_deceleration_(3.0),       // Maximum deceleration in m/s^2
      lateral_avoidance_gain_(0.5), // Gain for lateral avoidance
      prediction_horizon_(5.0),     // Prediction horizon in seconds
      vehicle_width_(0.1922),       // Vehicle width in meters
      vehicle_length_(0.2429)       // Vehicle length in meters
{
}

void PedestrianAvoidance::setParameters(double safe_distance, double emergency_distance,
                                        double max_deceleration, double lateral_gain)
{
    safe_distance_ = safe_distance;
    emergency_distance_ = emergency_distance;
    max_deceleration_ = max_deceleration;
    lateral_avoidance_gain_ = lateral_gain;
}

geometry_msgs::msg::Twist PedestrianAvoidance::computeAvoidanceCommand(
    const VehicleState &vehicle_state,
    const geometry_msgs::msg::Twist &desired_cmd,
    const std::vector<AvoidanceZone> &pedestrian_zones)
{
    // Starts desired command
    geometry_msgs::msg::Twist avoidance_cmd = desired_cmd;

    // Apply emergency stop if needed
    if (isEmergencyStop(vehicle_state, pedestrian_zones))
    {
        avoidance_cmd.linear.x = 0.0;
        avoidance_cmd.angular.z = 0.0;
        return avoidance_cmd;
    }

    // Apply longitudinal avoidance, speed reduction
    avoidance_cmd = applyLongitudinalAvoidance(vehicle_state, avoidance_cmd, pedestrian_zones);

    // Apply lateral avoidance, steering adjustment
    avoidance_cmd = applyLateralAvoidance(vehicle_state, avoidance_cmd, pedestrian_zones);

    return avoidance_cmd;
}

bool PedestrianAvoidance::isEmergencyStop(
    const VehicleState &vehicle_state,
    const std::vector<AvoidanceZone> &pedestrian_zones)
{
    for (const auto &zone : pedestrian_zones)
    {
        double distance = std::sqrt(
            std::pow(vehicle_state.position.x - zone.center.x, 2) +
            std::pow(vehicle_state.position.y - zone.center.y, 2));
        std::cout<<"[pedestrian_avoidance] Checking emergency stop condition..." << std::endl;
        std::cout<<"[pedestrian_avoidance] Safe distance: " << safe_distance_ << " m, Emergency distance: " << emergency_distance_ << " m" << std::endl;
        std::cout<<"[pedestrian_avoidance] Distance to pedestrian: " << distance << " m" << std::endl;
        std::cout<<"[pedestrian_avoidance] Pedestrian zone: center(" << zone.center.x << ", " << zone.center.y << "), radius: " << zone.radius << " m" << std::endl;
        std::cout<<"[pedestrian_avoidance] Vehicle state: position(" << vehicle_state.position.x << ", " << vehicle_state.position.y << "), speed: " << vehicle_state.speed << " m/s" << std::endl;
        // Check if pedestrian is directly in front and very close
        if (distance < emergency_distance_ &&
            isInVehiclePath(vehicle_state, zone, vehicle_width_))
        {
            std::cout << "[pedestrian_avoidance] EMERGENCY STOP TRIGGERED: " << distance << " m" << std::endl;
            return true; // Emergency stop required
        }
    }
    return false;
}

geometry_msgs::msg::Twist PedestrianAvoidance::applyLongitudinalAvoidance(
    const VehicleState &vehicle_state,
    const geometry_msgs::msg::Twist &desired_cmd,
    const std::vector<AvoidanceZone> &zones)
{
    geometry_msgs::msg::Twist cmd = desired_cmd;
    double min_ttc = std::numeric_limits<double>::max();

    // Find minimum time-to-collision (TTC)
    for (const auto &zone : zones)
    {
        if (isInVehiclePath(vehicle_state, zone))
        {
            double ttc = calculateTimeToCollision(vehicle_state, zone);
            min_ttc = std::min(min_ttc, ttc);
        }
    }

    // Apply speed reduction based on TTC
    if (min_ttc < prediction_horizon_)
    {
        double speed_factor = std::max(0.0, min_ttc / prediction_horizon_);
        cmd.linear.x *= speed_factor;

        // Additional deceleration for very close pedestrians
        if (min_ttc < 2.0)
        {
            double decel = std::min(max_deceleration_,
                                    (safe_distance_ - min_ttc * vehicle_state.speed) / min_ttc);

            cmd.linear.x = std::max(0.0, cmd.linear.x - decel);
        }
    }

    return cmd;
}

geometry_msgs::msg::Twist PedestrianAvoidance::applyLateralAvoidance(
    const VehicleState &vehicle_state,
    const geometry_msgs::msg::Twist &cmd,
    const std::vector<AvoidanceZone> &zones)
{
    geometry_msgs::msg::Twist avoidance_cmd = cmd;
    double total_lateral_force = 0.0;

    // Calculate repulsive forces from all pedestrians
    for (const auto &zone : zones)
    {
        double force = calculateRepulsiveForce(vehicle_state.position, zone);

        // Determine direction of avoidance, left/right
        double cross_product =
            (zone.center.x - vehicle_state.position.x) * std::sin(vehicle_state.heading) -
            (zone.center.y - vehicle_state.position.y) * std::cos(vehicle_state.heading);

        total_lateral_force += (cross_product > 0) ? -force : force;
    }

    // Apply lateral force as angular velocity adjustment
    double angular_adjustment = lateral_avoidance_gain_ * total_lateral_force;

    // Limit angular velocity
    const double max_angular_vel = 1.0; // rad/s
    angular_adjustment = std::max(-max_angular_vel, std::min(max_angular_vel, angular_adjustment));

    avoidance_cmd.angular.z += angular_adjustment;

    return avoidance_cmd;
}

double PedestrianAvoidance::calculateRepulsiveForce(
    const geometry_msgs::msg::Point &vehicle_pos,
    const AvoidanceZone &zone)
{
    double distance = std::sqrt(
        std::pow(vehicle_pos.x - zone.center.x, 2) +
        std::pow(vehicle_pos.y - zone.center.y, 2));
    if (distance > safe_distance_)
    {
        return 0.0;
    }

    // Exponential repulsive force
    double force = zone.urgency * std::exp(-(distance - zone.radius) / safe_distance_);
    return force;
}

double PedestrianAvoidance::calculateTimeToCollision(
    const VehicleState &vehicle_state,
    const AvoidanceZone &zone)
{
    // Relative position and velocity
    double rel_x = zone.center.x - vehicle_state.position.x;
    double rel_y = zone.center.y - vehicle_state.position.y;
    double rel_vx = zone.velocity.x - vehicle_state.velocity.x;
    double rel_vy = zone.velocity.y - vehicle_state.velocity.y;

    // Solve quadratic equation for collision time
    double a = rel_vx * rel_vx + rel_vy * rel_vy;
    double b = 2.0 * (rel_x * rel_vx + rel_y * rel_vy);
    double c = rel_x * rel_x + rel_y * rel_y - std::pow(zone.radius + vehicle_width_ / 2, 2);

    if (a < 1e-6)
    {
        return std::numeric_limits<double>::max(); // no relative motion
    }

    double discriminant = b * b - 4 * a * c;
    if (discriminant < 0)
    {
        return std::numeric_limits<double>::max(); // no collision
    }

    double t1 = (-b - std::sqrt(discriminant)) / (2 * a);
    double t2 = (-b + std::sqrt(discriminant)) / (2 * a);

    // Return smaller positive time
    if (t1 > 0 && t2 > 0)
    {
        return std::min(t1, t2);
    }
    else if (t1 > 0)
    {
        return t1;
    }
    else if (t2 > 0)
    {
        return t2;
    }
    else
    {
        return std::numeric_limits<double>::max(); // both times negative
    }
}

bool PedestrianAvoidance::isInVehiclePath(
    const VehicleState &vehicle_state,
    const AvoidanceZone &zone,
    double path_width)
{
    std::cout << "[pedestrian_avoidance] Checking if pedestrian is in vehicle path..." << std::endl;
    std::cout << "[pedestrian_avoidance] Vehicle heading: " << vehicle_state.heading << " rad" << std::endl;
    std::cout << "[pedestrian_avoidance] Vehicle position: (" << vehicle_state.position.x << ", " << vehicle_state.position.y << ")" << std::endl;
    std::cout << "[pedestrian_avoidance] Path width: " << path_width << " m" << std::endl;
    std::cout << "[pedestrian_avoidance] Pedestrian position: (" << zone.center.x << ", " << zone.center.y << ")" << std::endl;
    // Transform pedestrian position to vehicle coordinate frame
    double cos_h = std::cos(vehicle_state.heading);
    double sin_h = std::sin(vehicle_state.heading);

    double dx = zone.center.x - vehicle_state.position.x;
    double dy = zone.center.y - vehicle_state.position.y;

    double x_local = dx * cos_h + dy * sin_h;
    double y_local = -dx * sin_h + dy * cos_h;

    // Check if within path width and in front of vehicle
    std::cout << "[pedestrian_avoidance] Pedestrian local position: (" << x_local << ", " << y_local << ")" << std::endl;
    return (x_local > 0) && (std::abs(y_local) < path_width / 2.0);
}

std::vector<geometry_msgs::msg::Point> PedestrianAvoidance::predictVehicleTrajectory(
    const VehicleState &vehicle_state,
    const geometry_msgs::msg::Twist &cmd,
    double prediciton_time,
    double time_step)
{
    std::vector<geometry_msgs::msg::Point> trajectory;

    double x = vehicle_state.position.x;
    double y = vehicle_state.position.y;
    double theta = vehicle_state.heading;
    double v = cmd.linear.x;
    double omega = cmd.angular.z;

    for (double t = 0; t <= prediciton_time; t += time_step)
    {
        geometry_msgs::msg::Point point;
        point.x = x;
        point.y = y;
        point.z = 0.0;
        trajectory.push_back(point);

        // Update position using bicylcel model
        x += v * std::cos(theta) * time_step;
        y += v * std::sin(theta) * time_step;
        theta += omega * time_step;
    }

    return trajectory;
}

bool PedestrianAvoidance::checkTrajectoryCollision(
    const std::vector<geometry_msgs::msg::Point> &trajectory,
    const std::vector<AvoidanceZone> &pedestrian_zones,
    double &collision_time)
{
    collision_time = std::numeric_limits<double>::max();

    for (size_t i = 0; i < trajectory.size(); ++i)
    {
        const auto &point = trajectory[i];

        for (const auto &zone : pedestrian_zones)
        {
            double distance = std::sqrt(
                std::pow(point.x - zone.center.x, 2) +
                std::pow(point.y - zone.center.y, 2));
            if (distance < (zone.radius + vehicle_width_ / 2.0))
            {
                collision_time = i * 0.1; // Assuming time step of 0.1s
                return true;              // Collision detected
            }
        }
    }
    return false; // No collision detected
}

visualization_msgs::msg::MarkerArray PedestrianAvoidance::createVisualizationMarkers(
    const std::vector<AvoidanceZone> &zones,
    const std::vector<geometry_msgs::msg::Point> &trajectory)
{
    visualization_msgs::msg::MarkerArray markers;
    // // clear markers
    // visualization_msgs::msg::Marker marker1;
    // marker1.header.frame_id = "base_link";
    // marker1.header.stamp = rclcpp::Clock().now();
    // marker1.ns = "avoidance_zones";
    // marker1.id = 0;
    // marker1.type = visualization_msgs::msg::Marker::CYLINDER;
    // marker1.action = 3; // DELETEALL
    // markers.markers.push_back(marker1);

    // Add avoidance zones
    for (size_t i = 0; i < zones.size(); ++i)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "base_link";
        marker.header.stamp = rclcpp::Clock().now();
        marker.ns = "avoidance_zones";
        marker.id = i;
        marker.type = visualization_msgs::msg::Marker::CYLINDER;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.lifetime = rclcpp::Duration(2, 0);



        marker.pose.position = zones[i].center;
        marker.pose.orientation.w = 1.0;

        marker.scale.x = zones[i].radius * 2.0;
        marker.scale.y = zones[i].radius * 2.0;
        marker.scale.z = 0.1;

        marker.color.r = zones[i].urgency;
        marker.color.g = 1.0 - zones[i].urgency;
        marker.color.b = 0.0;
        marker.color.a = 0.5; // Set transparency

        markers.markers.push_back(marker);
    }

    // Add predicted trajectory
    if (!trajectory.empty())
    {
        visualization_msgs::msg::Marker traj_marker;
        traj_marker.header.frame_id = "base_link";
        traj_marker.header.stamp = rclcpp::Clock().now();
        traj_marker.ns = "predicted_trajectory";
        traj_marker.id = 0;
        traj_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        traj_marker.action = visualization_msgs::msg::Marker::ADD;

        traj_marker.scale.x = 0.1; // Line width
        traj_marker.color.r = 0.0;
        traj_marker.color.g = 0.0;
        traj_marker.color.b = 1.0;
        traj_marker.color.a = 1.0; // Opaque

        for (const auto &point : trajectory)
        {
            traj_marker.points.push_back(point);
        }

        markers.markers.push_back(traj_marker);
    }
    return markers;
}