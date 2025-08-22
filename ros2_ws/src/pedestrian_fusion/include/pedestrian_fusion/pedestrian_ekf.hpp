#ifndef PEDESTRIAN_EKF_HPP
#define PEDESTRIAN_EKF_HPP

#include <eigen3/Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/vector3.hpp>

class PedestrianEKF
{
public:
    PedestrianEKF();

    //Init filter with first measurement
    void initialize(const geometry_msgs::msg::Point& posititon, double timestamp);

    // Predict step (time update)
    void predict(double dt);

    // Update step with camera
    void updateCamera(const geometry_msgs::msg::Point& measurement, const Eigen::Matrix2d& R);

    //Update step with LiDAR
    void updateLiDAR(const geometry_msgs::msg::Point& measurement, const Eigen::Matrix2d& R);

    // Get current state estimate
    geometry_msgs::msg::Point getPosition() const;
    geometry_msgs::msg::Vector3 getVelocity() const;

    // Get state covariance for confidence estimation
    double getPositionUncertainty() const;

    // Check if filter is intialized
    bool isInitialized() const { return initialized_; }

private:
    // State vector: [x, y, vx, vy], position in 2d
    Eigen::Vector4d x_; // State estimate
    Eigen::Matrix4d P_; // State covariance
    Eigen::Matrix4d F_; // State transition model
    Eigen::Matrix4d Q_; // Process noise covariance

    // Measurement models
    Eigen::Matrix<double, 2, 4> H_; // Measurement model, only observes posisiton

    bool initialized_;
    double last_timestamp_;

    // Process noise parameters
    double process_noise_pos_;
    double process_noise_vel_;
};

#endif //PEDESTRIAN_EKF_HPP