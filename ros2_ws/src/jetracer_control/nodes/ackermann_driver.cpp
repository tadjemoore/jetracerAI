#include "rclcpp/rclcpp.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "rp2040_interface.hpp"

class AckermannDriver : public rclcpp::Node
{

public:
    AckermannDriver() : Node("ackermann_driver")
    {
        this->declare_parameter("i2c_bus", 1);
        this->declare_parameter("i2c_address", 0x10);

        int bus = this->get_parameter("i2c_bus").as_int();
        int addr = this->get_parameter("i2c_address").as_int();
        rp2040_ = std::make_shared<RP2040Interface>(bus, addr);

        sub_ = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
            "/cmd_drive", 10,
            std::bind(&AckermannDriver::drive_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Ackerman Driver Node Started");
    }

private:
    void drive_callback(const ackermann_msgs::msg:AckermannDriverStamped::SharedPtg msg)
    {
        float speed = msg->drive.speed; //m/s
        float steering = msg->drive.steering_angle; //radians 

        // map speed [-1,1] to motor PWM
        rp2040_->set_motor_throttle(speed, speed);
        // steering to servo
        rp2040_->set_steering_angle(steering);
    }

    std::shared_ptr<RP2040Interface> rp2040_;
    rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr sub_;
};

int main(int arc, char *arv[])
{
    rclcpp::init(arc, argv);
    rclcpp::spin(std::make_shared<AckermannDriver>());
    rclcpp::shutdown();
    return 0;
}