#include "rclcpp/rclcpp.hpp"
#include "ackermann_msgs/msg/ackermann_drive.hpp"

class AckermannDriver : public rclpp::Node {
public:
    AckermannDriver() : Node("ackermann_driver") {
        sub_= this->create_subscription<ackermann_msgs::msg::AckermannDrive(
            "cmd_drive", 10,
            std::bind(&AckermannDriver::drive_callback, this, std::placeholders::_1)
        );
        // TODO: add PWM/GPIO/I2C for car
    }

private:
    void drive_callback(const ackermann_msgs::msg::AckermannDrive::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Speed: %.2f, Steering: %.2f", msg->speed, msg->steering_angle);
    // send to the motor controller
    }
    rclcpp::Subscription<ackermann_msgs::msg::AckermannDrive>::SharedPtr sub_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<AckermannDriver>());
    rclcpp::shutdown();
    return 0;
}