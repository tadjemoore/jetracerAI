#include "pedestrian_fusion/pedestrian_ekf.hpp"
#include "cmath"

PedestrianEKF::PedestrianEKF()
    : initialized_(false),
      process_noise_pos_(0.15), // 15cm position noise
      process_noise_vel_(0.75)  // 0.75 m/s velocity noise
{
    // Initialize state vector [x, y, z, vx, vy, vz]
    x_.setZero();

    // Initialize state covariance matrix with high uncertainty
    P_ = Eigen::Matrix4d::Identity() * 10.0;

    // State transition model F, constant velocity model
    F_ = Eigen::Matrix4d::Identity();   // F will be updated in predict step based on dt

    // Measurement model H
    H_.setZero();
    H_(0, 0) = 1.0; // X position
    H_(1, 1) = 1.0; // Y position

    // Process noise covariance Q
    Q_.setZero();   //update by dt in predict()
}

void PedestrianEKF::initialize(const geometry_msgs::msg::Point& position, double timestamp)
{
    // Set initial state: position known, velocity unknown
    x_(0) = position.x;
    x_(1) = position.y;
    x_(2) = 0.0; // Initial velocity x
    x_(3) = 0.0; // Initial velocity y

    // Set initial covariance
    P_.setZero();
    P_(0, 0) = 0.1; // Low position x uncertainty, 10cm
    P_(1, 1) = 0.1; // Low position y uncertainty, 10cm
    P_(2, 2) = 1.0; // High velocity x uncertainty, 1 m/s
    P_(3, 3) = 1.0; // High velocity y uncertainty, 1 m/s

    last_timestamp_ = timestamp;
    initialized_ = true;
}

void PedestrianEKF::predict(double dt)
{
    if (!initialized_)
        return;

    // Update state transition matrix F with time step
    F_(0, 2) = dt; // x= x + vx * dt
    F_(1, 3) = dt; // y= y + vy * dt

    // Predict state: x= F * x
    x_ = F_ * x_;
    
    // Update process noise covariance Q based on dt
    double dt2 = dt * dt;
    double dt3 = dt2 * dt;
    double dt4 = dt3 * dt;

    Q_.setZero();
    // Position noise
    Q_(0, 0) = dt4 / 4.0 * process_noise_vel_ + dt2 * process_noise_pos_; // Position x noise
    Q_(1, 1) = dt4 / 4.0 * process_noise_vel_ + dt2 * process_noise_pos_; // Position y noise
    Q_(0, 2) = dt3 / 2.0 * process_noise_vel_;       // Velocity x noise
    Q_(1, 3) = dt2 / 2.0 * process_noise_vel_;       // Velocity y noise
    Q_(2, 0) = dt3 / 2.0 * process_noise_vel_; // Cross term
    Q_(3, 1) = dt3 / 2.0 * process_noise_vel_; // Cross term
    Q_(2, 2) = dt2 * process_noise_vel_;
    Q_(3, 3) = dt2 * process_noise_vel_;

    // Predict covariance: P = F * P * F' + Q
    P_ = F_ * P_ * F_.transpose() + Q_;
}

void PedestrianEKF::updateCamera(const geometry_msgs::msg::Point& measurement, const Eigen::Matrix2d& R)
{
    if (!initialized_)
        return;

    // Measurement vector z
    Eigen::Vector2d z;
    z(0) = measurement.x;
    z(1) = measurement.y;

    // Predicted measurement
    Eigen::Vector2d z_pred = H_ * x_;

    // Innovation, measurement residual
    Eigen::Vector2d y = z - z_pred;

    // Innovation covariance S = H * P * H' + R
    Eigen::Matrix2d S = H_ * P_ * H_.transpose() + R;

    // Kalman gain K = P * H' * S^-1
    Eigen::Matrix<double, 4, 2> K = P_ * H_.transpose() * S.inverse();

    // Update state estimate x = x + K * y
    x_ = x_ + K * y;

    // Update covariance P = (I - K * H) * P
    Eigen::Matrix4d I = Eigen::Matrix4d::Identity();
    P_ = (I - K * H_) * P_;
}

void PedestrianEKF::updateLidar(const geometry_msgs::msg::Point& measurement, const Eigen::Matrix2d& R)
{
    // For simplicity, use the same update as camera
    updateCamera(measurement, R);
}

geometry_msgs::msg::Point PedestrianEKF::getPosition() const
{
    geometry_msgs::msg::Point pos;
    pos.x = x_(0);
    pos.y = x_(1);
    pos.z = 0.0; // Assuming flat ground
    return pos;
}

geometry_msgs::msg::Vector3 PedestrianEKF::getVelocity() const
{
    geometry_msgs::msg::Vector3 vel;
    vel.x = x_(2);
    vel.y = x_(3);
    vel.z = 0.0;
    return vel;
}

double PedestrianEKF::getPositionUncertainty() const
{
    // Return the trace of the position covariance as a simple uncertainty metric
    return P_(0, 0) + P_(1, 1);
}