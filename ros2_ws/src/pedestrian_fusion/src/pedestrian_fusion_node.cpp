#include "pedestrian_fusion/pedestrian_fusion_node.hpp"

//TODO: replace TODOs with actual implementations \
// and remove placeholder comment

PedestrianFusionNode::PedestrianFusionNode() : Node("pedestrian_fusion_node")
{
    // camera intrinsics (example, replace with calibration)
    fx_ = 615.0;
    fy_ = 615.0;
    cx_ = 320.0;
    cy_ = 240.0;

    tf_buffer_=std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_=std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // sub to ros deep learning
    rdl_sub_.subscribe(this, "/ros_deep_learning/detections");
    pc_sub_.subscribe(this, "/lidar_points", rclcpp::QoS(10).get_rmw_qos_profile());

    // sync RDL and Lidar messages
    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), rdl_sub_, pc_sub_);
    sync_->registerCallback(std::bind(&PedestrianFusionNode::callback, this, std::placeholders::_1, std::placeholders::_2));

    // sub to lidar
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&PedestrianFusionNode::scanCallback, this, std::placeholders::_1));

    pedestrian_sub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/pedestrian_states", 10);

    RCLCPP_INFO(this->get_logger(), "Pedestrian fusion node started");
}

void PedestrianFusionNode::scanCallback(
    const sensor_msgs::msg::LaserScan::ConstSharedPtr& scan_msg)
{
    // Convert LaserScan to PointCloud2
    laser_geometry::LaserProjection projector;
    sensor_msgs::msg::PointCloud2 cloud_msg;
    projector.projectLaser(*scan_msg, cloud_msg);

    // publish and store
    pc_sub_.publish(cloud_msg); //NOTE: placeholder, replace with actual point cloud publisher
}

void PedestrianFusionNode::callback(
    const ros_deep_learning::msg::Detections::ConstSharedPtr& rdl_msg,
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& lidar_msg)
    {
        //convert lidar messgae to PCL point cloud
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(*lidar_msg, *cloud);

        camera_detections_.clear();

        //store RDL detections
        for(const auto& detection : rdl_msg->detections)
        {
            if (detection.class_id == "pedestrian")
            {
                // find matching lidar points in bounding box
                std::vector<pcl::PointXYZ> matched_points;

                for (const auto& point : cloud->points)
                {
                    // transform point to camera frame using tf2
                    geometry_msgs::msg::PointStamped p_lidar, p_camera;
                    p_lidar.header = lidar_msg->header;
                    p_lidar.point.x = point.x;
                    p_lidar.point.y = point.y;
                    p_lidar.point.z = point.z;

                    try{
                        p_camera = tf_buffer_->transform(p_lidar, "camera_link");
                    } catch (tf2::TransformException & ex) {
                        RCLCPP_WARN(this->get_logger(), "Transform failed: %s", ex.what());
                        continue;
                    }

                    if (p_camera.z() <= 0.0)
                        continue; // Ignore points behind the camera
                    {
                        // project to image frame
                        float u = (p_camera.x() * fx_ / p_camera.z()) + cx_;
                        float v = (p_camera.y() * fy_ / p_camera.z()) + cy_;

                        // Check if the point is within the bounding box
                        if(u>= detection.bbox.center.x - detection.bbox.size.x / 2 &&
                           u <= detection.bbox.center.x + detection.bbox.size.x / 2 &&
                           v >= detection.bbox.center.y - detection.bbox.size.y / 2 &&
                           v <= detection.bbox.center.y + detection.bbox.size.y / 2)
                        {
                            matched_points.push_back(point);
                        }
                    }

                    // estimate pedestrian position from lidar
                    if (!matched_points.empty())
                    {
                        // Compute average position of matched points
                        Eigen::Vector3f avg_position(0.0, 0.0, 0.0);
                        for (const auto& mp : matched_points)
                        {
                            avg_position += Eigen::Vector3f(mp.x, mp.y, mp.z);
                        }
                        avg_position /= matched_points.size();

                        geometry_msgs::msg::Pose pose;
                        pose.position.x = avg_position.x();
                        pose.position.y = avg_position.y();
                        pose.position.z = avg_position.z();
                        camera_detections_.push_back(pose);
                    }
                    
                }
            }
        }

        run_lidar_inference(cloud);
        fuse_results();
    }

void PedestrianFusionNode::run_lidar_inference(const pcl::PointCloud < pcl::PointXYZ>::Ptr &cloud)
{
    //TODO: load point pillars engine and inference
    // load lidar.engine once in constructor
    // convert PCL cloud to pillar input format
    // run TensorRT context enqueue
    // retrieve bounding boxes for pedestrians (x, y, z)

    // placeholder detection
    lidar_detections_.clear();
    geometry_msgs::msg::Pose pose;
    pose.position.x = 3.0; // Example x coordinate
    pose.position.y = 4.0; // Example y coordinate
    pose.position.z = 0.0; // Example z coordinate
    lidar_detections_.push_back(pose);
}

void PedestrianFusionNode::fuse_results()
{
    //TODO: add EKF
    geometry_msgs::msg::PoseArray poses;
    poses.header.stamp = this->now();
    poses.header.frame_id = "base_link";

    // placeholder, merge camera and lidar detections
    poses.poses.insert(poses.poses.end(), camera_detections_.begin(), camera_detections_.end());
    poses.poses.insert(poses.poses.end(), lidar_detections_.begin(), lidar_detections_.end());

    pedestrian_pub_->publish(poses);
}