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
using boost::asio::buffer;
using boost::asio::io_service;
using boost::asio::serial_port;
using boost::asio::write;

class JetRacerNode : public rclcpp::Node{
public:
    JetRacerNode()
    : Node("jetracer"),
      iosev_(),
      sp_(iosev_),
      publish_odom_transform_(true),
      x_(0.0),
      y_(0.0),
      yaw_(0.0),
      kp_(0), ki(0), kd_(0),
      linear_correction_(1.0),
      servo_bias_(0),
      a_(-0.016073f), 
      b_(0.176183f), 
      c_(-23.428084f), 
      d_(1500.0f)
    {
        this->declare_parameter<std::string>("port_name", "/dev/ttyACM0");
        this->declare_parameter<bool>("publish_odom_transform", true);
        this->declare_parameter<double>("linear_correction", 1.0);
        this->declare_parameter<double>("coefficient_a", -0.16073);
        this->declare_parameter<double>("coefficient_b", 0.176183);
        this->declare_parameter<double>("coefficient_c", -23.428084);
        this->declare_parameter<double>("coefficient_d", 1500.0);

        this->get_parameter("port_name", port_name_);
        this->get_parameter("publish_odom_transform", publish_odom_transform_);
        this->get_parameter("linear_correction", linear_correction_);
        this->get_parameter("coefficient_a", a_);
        this->get_parameter("coefficient_b", b_);
        this->get_parameter("coefficient_c", c_);
        this->get_parameter("coefficient_d", d_);

        //serial port
        boost::system::error_code ec;
        sp_.open(port_name_, ec);

        if (ec) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open serial port: %s", ec.message().c_str());
            throw std::runtime_error("Failed to open serial port");
        }

        sp_.set_option(boost::asio::serial_port_base::baud_rate(115200));
        sp_.set_option(boost::asio::serial_port_base::flow_control(boost::asio::serial_port_base::flow_control::none));
        sp_.set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
        sp_.set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));
        sp_.set_option(boost::asio::serial_port_base::character_size(8));

        //pubs
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", 10);
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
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

        last_time_ = this->now();
        last_cmd_time = this->now();

        // send init coe
        SetCoefficient(a_, b_, c_, d_);

        // launch serial read thread
        serial_thread_ = std::thread(std::bind(&JetRacerNode::serial_task, this));

        // timer to send velo at 50hz
        velocity_timer_ = this->create_wall_timer(20ms, std::bind(&JetRacerNode::send_velocity, this));
    }
    ~JetRacerNode(){
        if (serial_thread_.joinable()) {
            serial_thread_.join();
        }
    }

private:
    uint8_t checksum(uint8_t* buf, size_t len) 
    {
        uint8_t sum = 0x00;
        for (size_t i = 0; i < len; i++) 
        {
            sum += buf[i];
        }
        return sum;
    }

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
        tmp[10] = ((int16_t)(linear_correction * 1000) >> 8) & 0xff;
        tmp[11] = ((int16_t)(linear_correction * 1000) & 0xff);
        tmp[12] = ((int16_t)servo_bias >> 8) & 0xff;
        tmp[13] = ((int16_t)servo_bias) & 0xff;
        tmp[14] = checksum(tmp, 14);
        write(sp_, boost::asio::buffer(tmp, 15));
        RCLCPP_INFO(this->get_logger(), "SetParams: p=%d i=%d d=%d linear_correciton=%f servo_bias=%d", p, i, d, linear_correction, servo_bias);
    }
    
    void SetCoefficient(float a, float b, float c, float d){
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
        write(sp_, boost::asio::buffer(tmp, 21));
        RCLCPP_INFO(this->get_logger(), "SetCoefficient: a=%f, b=%f, c=%f, d=%f", a, b, c, d);
    }

    void SetVelocity(double x, double y, double yaw) 
    {
        uint8_t tmp[11];
        tmp[0] = 0xAA;
        tmp[1] = 0x55;
        tmp[2] = 0x0B;
        tmp[3] = 0x11;
        tmp[4] = ((int16_t)(x * 1000) >> 8) & 0xff;
        tmp[5] = ((int16_t)(x * 1000)) & 0xff;
        tmp[6] = ((int16_t)(y * 1000) >> 8) & 0xff;
        tmp[7] = ((int16_t)(y * 1000)) & 0xff;
        tmp[8] = ((int16_t)(yaw * 1000) >> 8) & 0xff;
        tmp[9] = ((int16_t)(yaw * 1000)) & 0xff;
        tmp[10] = checksum(tmp, 10);
        write(sp_, boost::asio::buffer(tmp, 11));
    }


    void send_velocity(){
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

    void serial_task(){
        enum FrameState
        {
            State_Head1,
            State_Head2,
            State_Size,
            State_Data,
            State_CheckSum,
            State_Handle
        };
        FrameState state = State_Head1;

        uint8_t frame_size = 0;
        uint8_t frame_sum = 0;
        uint8_t frame_type = 0;
        uint8_t data[50] = {0};

        rclcpp::Time now_time, last_time = this->now();

        while (rclcpp::ok()) 
        {
            try
            {
                switch (state) 
                {
                    case State_Head1:
                        boost::asio::read(sp_, boost::asio::buffer(&data[0], 1));
                        state = (data[0] == 0xAA) ? State_Head2 : State_Head1;
                        break;
                    case State_Head2:
                        boost::asio::read(sp_, boost::asio::buffer(&data[1], 1));
                        state = (data[1] == 0x55 ? State_Size : State_Head1);
                        break;
                    case State_Size:
                        boost::asio::read(sp_, boost::asio::buffer(&data[2], 1));
                        frame_size = data[2];
                        state = State_Data;
                        break;
                    case State_Data:
                        boost::asio::read(sp_, boost::asio::buffer(&data[3], frame_size - 4));
                        frame_type = data[3];
                        state = State_CheckSum;
                        break;
                    case State_CheckSum:
                        boost::asio::read(sp_, boost::asio::buffer(&data[frame_size - 1], 1));
                        frame_sum = checksum(data, frame_size - 1);
                        if(data[frame_size-1]==frame_sum)
                        {
                            state = State_Handle;
                        } else 
                        {
                            RCLCPP_WARN(this->get_logger(), "Checksum error");
                            state = State_Head1;
                        }
                        break;
                    case State_Handle:
                    {
                        now_time = this->now();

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

                        sensor_msgs::msg::Imu imu_msg;
                        imu_msg.header.stamp = now_time;
                        imu_msg.header.frame_id = "imu_link";

                        imu_msg.angular_velocity.x = imu_list[0];
                        imu_msg.angular_velocity.y = imu_list[1];
                        imu_msg.angular_velocity.z = imu_list[2];

                        imu_msg.linear_acceleration.x = imu_list[3];
                        imu_msg.linear_acceleration.y = imu_list[4];
                        imu_msg.linear_acceleration.z = imu_list[5];

                        tf2::Quaternion q;
                        q.setRPY(0, 0, imu_list[8]);
                        imu_msg.orientation.x = q.x();
                        imu_msg.orientation.y = q.y();
                        imu_msg.orientation.z = q.z();
                        imu_msg.orientation.w = q.w();

                        imu_msgs.orientation_covariance = {1e6, 0, 0, 0, 1e6, 0, 0, 0, 0.05};
                        imu_msgs.angular_velocity_covariance = {1e6, 0, 0, 0, 1e6, 0, 0, 0, 1e6};
                        imu_msgs.linear_acceleration_covariance = {1e-2, 0, 0, 0, 0, 0, 0, 0, 0};
                        imu_pub_->publish(imu_msg);

                        double odom_list[6];
                        odom_list[0] = static_cast<double>(static_cast<int16_t>(data[22] << 8 | data[23])) / 1000.0;
                        odom_list[1] = static_cast<double>(static_cast<int16_t>(data[24] << 8 | data[25])) / 1000.0;
                        odom_list[2] = static_cast<double>(static_cast<int16_t>(data[26] << 8 | data[27])) / 1000.0;

                        odom_list[3] = static_cast<double>(static_cast<int16_t>(data[28] << 8 | data[29])) / 1000.0;
                        odom_list[4] = static_cast<double>(static_cast<int16_t>(data[30] << 8 | data[31])) / 1000.0;
                        odom_list[5] = static_cast<double>(static_cast<int16_t>(data[32] << 8 | data[33])) / 1000.0;

                        nav_msgs::msg::Odometry odom_msg;
                        odom_msg.header.stamp = now_time;
                        odom_msg.header.frame_id="odom";
                        odom_msg.child_frame_id = "base_link";

                        odom_msg.pose.pose.position.x = odom_list[0];
                        odom_msg.pose.pose.position.y = odom_list[1];
                        odom_msg.pose.pose.position.z = 0.0;

                        tf2::Quaternion odom_q;
                        q.setRPY(0, 0, odom_list[2]);
                        odom_trans.transform.rotation.x = q.x();
                        odom_trans.transform.rotation.y = q.y();
                        odom_trans.transform.rotation.z = q.z();
                        odom_trans.transform.rotation.w = q.w();

                        double dt = (now_time - last_time).seconds();
                        if(dt<=0.0)
                            dt = 0.01;
                        odom_msg.twist.twist.linear.x = odom_list[3] / dt;
                        odom_msg.twist.twist.linear.y = odom_list[4] / dt;
                        odom_msg.twist.twist.angular.z = odom_list[5] / dt;

                        odom_msg.twist.covariance = {
                            1e-9, 0, 0, 0, 0, 0,
                            0, 1e-3, 1e-9, 0, 0, 0,
                            0, 0, 1e6, 0, 0, 0,
                            0, 0, 0, 1e6, 0, 0,
                            0, 0, 0, 0, 1e6, 0,
                            0, 0, 0, 0, 0, 0.1};

                        odom_msg.pose.covariance = {
                            1e-9, 0, 0, 0, 0, 0,
                            0, 1e-3, 1e-9, 0, 0, 0,
                            0, 0, 1e6, 0, 0, 0,
                            0, 0, 0, 1e6, 0, 0,
                            0, 0, 0, 0, 1e6, 0,
                            0, 0, 0, 0, 0, 1e3};

                        odom_pub_->(publish_odom_transform_);

                        odom_trans.transform.translation.x = odom_list[0];
                        odom_trans.transform.translation.y = odom_list[1];
                        odom_trans.transform.translation.z = 0.0;

                        odom_quat = tf::createQuaternionMsgFromYaw(odom_list[2]);
                        odom_trans.transform.rotation = odom_quat;

                        odom_msgs.pose.pose.orientaion = odom_quat;

                        odom_pub_->publish(odom_msg);

                        if (publish_odom_transform)
                        {
                            geometry_msgs::msg::TransformStamped odom_tf;
                            odom_tf.header.stamp = now_time;
                            odom_tf.header.frame_id = "odom";
                            odom_tf.child_frame_id = "base_link";
                            odom_tf.transform.translation.x = odom_list[0];
                            odom_tf.transform.translation.y = odom_list[1];
                            odom_tf.transform.translation.z = 0.0;

                            odom_tf.transform.rotation.x = q.x();
                            odom_tf.transform.rotation.y = q.y();
                            odom_tf.transform.rotation.z = q.z();
                            odom_tf.transform.rotation.w = q.w();

                            tf_broadcaster_->sendTransform(odom_tf);
                        }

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
            } 
            catch (const std::exception& e) 
            {
                RCLCPP_ERROR(this->get_logger(), "Exception in serial_task: %s", e.what());
            }

            loop_rate.sleep();
            }
        }

    int main(int arc, char** argv)
    {
        rclcpp::init(argc, argv, "ws_serial_node");
        rclcpp::NodeHandle nh;
        rclcpp::NodeHandle pnh("~");

        pnh.param<std::string>("port", port_name, "/dev/ttyTHS1");
        pnh.param<bool>("publish_odom_tf", publish_odom_transform, true);

        imu_pub = nh.advertise<sensor_msgs::Imu>("imu/data_raw", 50);
        odom_pub = ng.advertise<nav_msgs::Odometry>("odom", 50);
        lvel_pub = ng.advertise<std_msgs::Int32>("left_motor_velocity", 50);
        rvel_pub = ng.advertise<std_msgs::Int32>("right_motor_velocity", 50);
        lset_pub = ng.advertise<std_msgs::Int32>("left_motor_setpoint", 50);
        rset_pub = ng.advertise<std_msgs::Int32>("right_motor_setpoint", 50);

        try
        {
            boost::asio::io_service io;
            sp = boost::asio::serial_port(io, port_name);
            sp.set_option(boost::asio::serial_port_base::baud_rate(115200));
        }
        catch(std::exception& e)
        {
            ROS_FATAL_STREAM("Failed to open serial port: " << e.what());
            return -1;
        }
        std::thread t(serial_task);
        rclcpp::spin();
        t.join();
        return0;
    }
}
};
