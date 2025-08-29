#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/int32.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include <boost/asio.hpp>
#include <thread>
#include <chrono>
#include <mutex>
#include <cstring>
#include <cmath>

using namespace std::chrono_literals;

class JetRacerNode : public rclcpp::Node
{
public:
    JetRacerNode()
    : Node("jetracer"),
      io_(),
      serial_(io_),
      publish_odom_transform_(false),
      x_(0.0),
      y_(0.0),
      yaw_(0.0)
    {
        this->declare_parameter<std::string>("port_name", "/dev/ttyACM0");
        this->declare_parameter<bool>("publish_odom_transform", false);

        this->declare_parameter<double>("linear_correction", 1.0);
        this->declare_parameter<double>("coefficient_a", -0.016073);
        this->declare_parameter<double>("coefficient_b", 0.176183);
        this->declare_parameter<double>("coefficient_c", -23.428084);
        this->declare_parameter<double>("coefficient_d", 1500.0);

        this->declare_parameter<int>("kp", 350);
        this->declare_parameter<int>("ki", 120);
        this->declare_parameter<int>("kd", 0);
        this->declare_parameter<int>("servo_bias", 0);

        int kp, ki, kd, servo_bias;
        this->get_parameter("kp", kp);
        this->get_parameter("ki", ki);
        this->get_parameter("kd", kd);
        this->get_parameter("servo_bias", servo_bias);

        this->get_parameter("linear_correction", linear_correction_);
        this->get_parameter("coefficient_a", coefficient_a_);
        this->get_parameter("coefficient_b", coefficient_b_);
        this->get_parameter("coefficient_c", coefficient_c_);
        this->get_parameter("coefficient_d", coefficient_d_);


        this->get_parameter("port_name", port_name_);
        this->get_parameter("publish_odom_transform", publish_odom_transform_);

        //serial port
        boost::system::error_code ec;
        serial_.open(port_name_, ec);

        if (ec) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open serial port: %s", ec.message().c_str());
            throw std::runtime_error("Failed to open serial port");
        }

        serial_.set_option(boost::asio::serial_port_base::baud_rate(115200));
        serial_.set_option(boost::asio::serial_port_base::flow_control(boost::asio::serial_port_base::flow_control::none));
        serial_.set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
        serial_.set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));
        serial_.set_option(boost::asio::serial_port_base::character_size(8));

        //pubs
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", 10);
        odom_raw_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom_raw", 10);  // For EKF input
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);         // For filtered output (if needed)
        lvel_pub_ = this->create_publisher<std_msgs::msg::Int32>("motor/lvel", 10);
        rvel_pub_ = this->create_publisher<std_msgs::msg::Int32>("motor/rvel", 10);
        lset_pub_ = this->create_publisher<std_msgs::msg::Int32>("motor/lset", 10);
        rset_pub_ = this->create_publisher<std_msgs::msg::Int32>("motor/rset", 10);

        //subs
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10,
            [this](geometry_msgs::msg::Twist::SharedPtr msg)
            {
                std::lock_guard<std::mutex> lock(cmd_mutex_);
                x_ = msg->linear.x;
                y_ = msg->linear.y;
                yaw_ = msg->angular.z;
                last_cmd_time_ = this->now();
            });

        // tf broadcast
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        last_cmd_time_ = this->now();

        // launch serial read thread
        serial_thread_ = std::thread(std::bind(&JetRacerNode::serial_task, this));

        // timer to send velo at 50hz
        velocity_timer_ = this->create_wall_timer(20ms, std::bind(&JetRacerNode::send_velocity, this));

        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        SetParams(kp, ki, kd, linear_correction_, servo_bias);
        SetCoefficient(coefficient_a_, coefficient_b_, coefficient_c_, coefficient_d_);
    }
    ~JetRacerNode(){
        if (serial_thread_.joinable()) 
        {
            serial_thread_.join();
        }
        if(serial_.is_open())
        {
            serial_.close();
        }
    }

private:
// members
boost::asio::io_service io_;
boost::asio::serial_port serial_;
std::string port_name_;
bool publish_odom_transform_;
double linear_correction_;
double coefficient_a_, coefficient_b_, coefficient_c_, coefficient_d_;

rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_, odom_raw_pub_;
rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr lvel_pub_, rvel_pub_, lset_pub_, rset_pub_;
rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

std::thread serial_thread_;
std::mutex cmd_mutex_;

rclcpp::TimerBase::SharedPtr velocity_timer_;

double x_, y_, yaw_;
rclcpp::Time last_cmd_time_;
geometry_msgs::msg::TransformStamped odom_trans;
geometry_msgs::msg::Quaternion odom_quat;

uint8_t checksum(uint8_t *buf, size_t len)
{
    uint8_t sum = 0x00;
    for (size_t i = 0; i < len; i++)
    {
        sum += buf[i];
    }
    return sum;
}
    //PID
    void SetParams(int p, int i, int d, double linear_acceleration, int servo_bias)
    {
        uint8_t tmp[15];
        tmp[0] = 0xAA;
        tmp[1] = 0x55;
        tmp[2] = 0x0F;
        tmp[3] = 0x12;
        tmp[4] = (p >> 8) & 0xff;
        tmp[5] = p & 0xff;
        tmp[6] = (i >> 8) & 0xff;
        tmp[7] = i & 0xff;
        tmp[8] = (d >> 8) & 0xff;
        tmp[9] = d & 0xff;
        tmp[10] = ((int16_t)(linear_acceleration * 1000) >> 8) & 0xff;
        tmp[11] = ((int16_t)(linear_acceleration * 1000) & 0xff);
        tmp[12] = ((int16_t)servo_bias >> 8) & 0xff;
        tmp[13] = ((int16_t)servo_bias) & 0xff;
        tmp[14] = checksum(tmp, 14);
        write(serial_, boost::asio::buffer(tmp, 15));
        RCLCPP_INFO(this->get_logger(), "SetParams: p=%d i=%d d=%d linear_acceleration=%f servo_bias=%d", p, i, d, linear_acceleration, servo_bias);
    }
    
    void SetCoefficient(float a, float b, float c, float d)
    {
        uint8_t tmp[21];
        tmp[0] = 0xAA;
        tmp[1] = 0x55;
        tmp[2] = 0x15;
        tmp[3] = 0x13;
        memcpy(&tmp[4], &a, sizeof(float));
        memcpy(&tmp[8], &b, sizeof(float));
        memcpy(&tmp[12], &c, sizeof(float));
        memcpy(&tmp[16], &d, sizeof(float));
        tmp[20] = checksum(tmp, 20);
        write(serial_, boost::asio::buffer(tmp, 21));
        RCLCPP_INFO(this->get_logger(), "SetCoefficient: a=%f, b=%f, c=%f, d=%f", a, b, c, d);
    }

    void SetVelocity(double x, double y, double yaw) 
    {
        uint8_t buf[11];
        buf[0] = 0xAA;
        buf[1] = 0x55;
        buf[2] = 0x0B;
        buf[3] = 0x11;
        buf[4] = ((int16_t)(x * 1000) >> 8) & 0xff;
        buf[5] = ((int16_t)(x * 1000)) & 0xff;
        buf[6] = ((int16_t)(y * 1000) >> 8) & 0xff;
        buf[7] = ((int16_t)(y * 1000)) & 0xff;
        buf[8] = ((int16_t)(yaw * 1000) >> 8) & 0xff;
        buf[9] = ((int16_t)(yaw * 1000)) & 0xff;
        buf[10] = checksum(buf, 10);
        boost::asio::write(serial_, boost::asio::buffer(buf, 11));
    }


    void send_velocity()
    {
        auto now = this->now();
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        if ((now - last_cmd_time_).seconds()>1.0)
        {
            x_ = 0.0;
            y_ = 0.0;
            yaw_ = 0.0;
        }
        SetVelocity(x_, y_, yaw_);
    }

    void serial_task()
    {
        enum FrameState
        {
            HEAD1,
            HEAD2,
            SIZE,
            DATA,
            CHECKSUM,
        };

        FrameState state = HEAD1;

        uint8_t frame_size = 0;
        uint8_t data[50];
        size_t data_index = 0;

        rclcpp::Rate rate(200);

        while (rclcpp::ok()) 
        {
            try
            {
                switch (state) 
                {
                    case HEAD1:
                        boost::asio::read(serial_, boost::asio::buffer(&data[0], 1));
                        if(data[0]==0xAA)
                            state = HEAD2;
                        break;
                    case HEAD2:
                        boost::asio::read(serial_, boost::asio::buffer(&data[1], 1));
                        if(data[1]==0x55)
                            state = SIZE;
                        else
                            state = HEAD1;
                        break;
                    case SIZE:
                        boost::asio::read(serial_, boost::asio::buffer(&data[2], 1));
                        frame_size = data[2];
                        if(frame_size > sizeof(data))
                        {
                            RCLCPP_WARN(this->get_logger(), "Frame size too large");
                            state = HEAD1;
                        }
                        else
                        {
                            data_index = 3;
                            state = DATA;
                        }
                        break;
                    case DATA:
                        boost::asio::read(serial_, boost::asio::buffer(&data[data_index], frame_size - 4));
                        state = CHECKSUM;
                        break;
                    case CHECKSUM:
                    {
                        uint8_t received_checksum;
                        boost::asio::read(serial_, boost::asio::buffer(&received_checksum, 1));
                        uint8_t calc_checksum = checksum(data, frame_size - 1);
                        if(received_checksum == calc_checksum)
                        {
                            handle_frame(data, frame_size);
                        }
                        else
                        {
                            RCLCPP_WARN(this->get_logger(), "Checksum mismatch");
                        }
                        state = HEAD1;
                        break;
                    }
                }
            }
            catch(const std::exception &e)
            {
                RCLCPP_ERROR(this->get_logger(), "Serial exceptioin: %s", e.what());
                state = HEAD1;
            }
            rate.sleep();
        }
    }

    void handle_frame(uint8_t *data, uint8_t frame_size)
    {
        rclcpp::Time now_time = this->get_clock()->now();
        static rclcpp::Time last_time = now_time;

        double imu_list[9];
        imu_list[0] = ((int16_t)(data[4] << 8 | data[5])) / 32768.0 * 2000.0 / 180.0 * M_PI;
        imu_list[1] = ((int16_t)(data[6] << 8 | data[7])) / 32768.0 * 2000.0 / 180.0 * M_PI;
        imu_list[2] = ((int16_t)(data[8] << 8 | data[9])) / 32768.0 * 2000.0 / 180.0 * M_PI;

        imu_list[3] = ((int16_t)(data[10] << 8 | data[11])) / 32768.0 * 2.0 * 9.8;
        imu_list[4] = ((int16_t)(data[12] << 8 | data[13])) / 32768.0 * 2.0 * 9.8;
        imu_list[5] = ((int16_t)(data[14] << 8 | data[15])) / 32768.0 * 2.0 * 9.8;

        imu_list[6] = ((int16_t)(data[16] << 8 | data[17])) / 10.0;
        imu_list[7] = ((int16_t)(data[18] << 8 | data[19])) / 10.0;
        imu_list[8] = ((int16_t)(data[20] << 8 | data[21])) / 10.0;

        // MOVED: Declare odom_list before using it in debug output
        double odom_list[6];
        odom_list[0] = static_cast<double>(static_cast<int16_t>(data[22] << 8 | data[23])) / 1000.0 * linear_correction_;
        odom_list[1] = static_cast<double>(static_cast<int16_t>(data[24] << 8 | data[25])) / 1000.0 * linear_correcition_;
        odom_list[2] = static_cast<double>(static_cast<int16_t>(data[26] << 8 | data[27])) / 1000.0;

        odom_list[3] = static_cast<double>(static_cast<int16_t>(data[28] << 8 | data[29])) / 1000.0 * linear_correction_;
        odom_list[4] = static_cast<double>(static_cast<int16_t>(data[30] << 8 | data[31])) / 1000.0 * linear_correction_;
        odom_list[5] = static_cast<double>(static_cast<int16_t>(data[32] << 8 | data[33])) / 1000.0;

        sensor_msgs::msg::Imu imu_msg;
        imu_msg.header.stamp = now_time;
        imu_msg.header.frame_id = "base_imu_link";

        // Add debug output to see the raw values
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "IMU raw angular vel: [%.3f, %.3f, %.3f] | Odom velocities: [%.3f, %.3f, %.3f]",
            imu_list[0], imu_list[1], imu_list[2],
            odom_list[3], odom_list[4], odom_list[5]);

        // The IMU angular velocity, might be bias
        imu_msg.angular_velocity.x = imu_list[0];
        imu_msg.angular_velocity.y = imu_list[1];
        imu_msg.angular_velocity.z = imu_list[2];  // This is the problematic one

        // Add IMU bias correction for Z-axis angular velocity
        static double imu_z_bias = 0.0;
        static bool bias_initialized = false;
        static int bias_sample_count = 0;
        static double bias_accumulator = 0.0;

        // Calibrate bias over first 100 samples when stationary
        if (!bias_initialized) {
            bias_accumulator += imu_list[2];
            bias_sample_count++;
            if (bias_sample_count >= 100) {
                imu_z_bias = bias_accumulator / bias_sample_count;
                bias_initialized = true;
                RCLCPP_INFO(this->get_logger(), "IMU Z-axis bias calibrated: %.6f rad/s", imu_z_bias);
            }
        }

        // Apply bias correction
        imu_msg.angular_velocity.z = imu_list[2] - imu_z_bias;

        // Continue with the rest of the IMU processing...
        imu_msg.linear_acceleration.x = imu_list[3];
        imu_msg.linear_acceleration.y = imu_list[4];
        imu_msg.linear_acceleration.z = imu_list[5];
        
        double imu_heading = imu_list[8];
        imu_heading = imu_heading * M_PI / 180.0; // Convert to radians

        tf2::Quaternion q_imu;
        q_imu.setRPY(0, 0, imu_heading);
        q_imu.normalize();
        imu_msg.orientation.x = q_imu.x();
        imu_msg.orientation.y = q_imu.y();
        imu_msg.orientation.z = q_imu.z();
        imu_msg.orientation.w = q_imu.w();

        imu_msg.orientation_covariance = {1e6, 0, 0, 0, 1e6, 0, 0, 0, 0.01};
        imu_msg.angular_velocity_covariance = {1e6, 0, 0, 0, 1e6, 0, 0, 0, 1e-4};
        imu_msg.linear_acceleration_covariance = {0.1, 0, 0, 0, 0.1, 0, 0, 0, 0.1};
        imu_pub_->publish(imu_msg);

        // Create odometry message (odom_list already declared above)
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = now_time;
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_footprint";

        odom_msg.pose.pose.position.x = odom_list[0];
        odom_msg.pose.pose.position.y = odom_list[1];
        odom_msg.pose.pose.position.z = 0.0;

        tf2::Quaternion q_odom;
        q_odom.setRPY(0, 0, odom_list[2]);
        odom_msg.pose.pose.orientation.x = q_odom.x();
        odom_msg.pose.pose.orientation.y = q_odom.y();
        odom_msg.pose.pose.orientation.z = q_odom.z();
        odom_msg.pose.pose.orientation.w = q_odom.w();

        double dt = (now_time - last_time).seconds();
        if (dt > 0.0)
        {
        odom_msg.twist.twist.linear.x = odom_list[3] / dt;
        odom_msg.twist.twist.linear.y = odom_list[4] / dt;
        odom_msg.twist.twist.angular.z = odom_list[5] / dt;
        }
        else
        {
            odom_msg.twist.twist.linear.x = 0.0;
            odom_msg.twist.twist.linear.y = 0.0;
            odom_msg.twist.twist.angular.z = 0.0;
        }

        odom_msg.twist.covariance = {
            1e-9, 0, 0, 0, 0, 0,
            0, 1e-3, 1e-9, 0, 0, 0,
            0, 0, 1e6, 0, 0, 0,
            0, 0, 0, 1e6, 0, 0,
            0, 0, 0, 0, 1e6, 0,
            0, 0, 0, 0, 0, 0.1
        };

        odom_msg.pose.covariance = {
            1e-9, 0, 0, 0, 0, 0,
            0, 1e-3, 1e-9, 0, 0, 0,
            0, 0, 1e6, 0, 0, 0,
            0, 0, 0, 1e6, 0, 0,
            0, 0, 0, 0, 1e6, 0,
            0, 0, 0, 0, 0, 1e3
        };

        // Always publish raw odometry for EKF
        odom_raw_pub_->publish(odom_msg);

        // Continue with motor data...
        std_msgs::msg::Int32 lvel_msg, rvel_msg, lset_msg, rset_msg;
        lvel_msg.data = static_cast<int16_t>((data[34] << 8 | data[35]));
        rvel_msg.data = static_cast<int16_t>((data[36] << 8 | data[37]));
        lset_msg.data = static_cast<int16_t>((data[38] << 8 | data[39]));
        rset_msg.data = static_cast<int16_t>((data[40] << 8 | data[41]));

        lvel_pub_->publish(lvel_msg);
        rvel_pub_->publish(rvel_msg);
        lset_pub_->publish(lset_msg);
        rset_pub_->publish(rset_msg);

        last_time = now_time;
    }
};

int main(int arc, char** argv)
{
    rclcpp::init(arc, argv);
    auto node = std::make_shared<JetRacerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
};
