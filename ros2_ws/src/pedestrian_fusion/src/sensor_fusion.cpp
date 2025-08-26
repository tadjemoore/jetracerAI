#include "pedestrian_fusion/sensor_fusion.hpp"

SensorFusion::SensorFusion(tf2_ros::Buffer &tf_buffer, double association_threshold,
                            double fx, double fy, double cx, double cy)
    : tf_buffer_(tf_buffer), association_threshold_(association_threshold),
      fx_(fx), fy_(fy), cx_(cx), cy_(cy)
{
}

void SensorFusion::update(const std::vector<vision_msgs::msg::Detection2D> &current_camera_detections_,
                          const std::vector<geometry_msgs::msg::Point> &current_lidar_detections_,
                          const rclcpp::Time &stamp)
{
    fused_detections_.clear();
    associateDetections(current_camera_detections_, current_lidar_detections_, stamp);
}

void SensorFusion::associateDetections(const std::vector<vision_msgs::msg::Detection2D> &current_camera_detections_,
                                        const std::vector<geometry_msgs::msg::Point> &current_lidar_detections_,
                                        const rclcpp::Time &stamp)
{
    double current_time = stamp.seconds();

    // Association threshold for existing tracks
    const double association_threshold = .75; // meters

    // First pass: try to associate with existing tracks
    std::vector<bool> camera_matched(current_camera_detections_.size(), false);
    std::vector<bool> track_matched(fused_detections_.size(), false);

    for (size_t cam_idx = 0; cam_idx < current_camera_detections_.size(); ++cam_idx)
    {
        if (camera_matched[cam_idx])
            continue;

        const auto &cam_detection = current_camera_detections_[cam_idx];
        double estimated_distance = estimateDistanceFromBbox(cam_detection);
        geometry_msgs::msg::Point cam_point = transformCameraToBaseLink(cam_detection, estimated_distance, stamp);
        cam_point.z = 0.0;

        double best_distance = association_threshold;
        int best_track_idx = -1;

        // Find closest existing track
        for (size_t track_idx = 0; track_idx < fused_detections_.size(); ++track_idx)
        {
            if (track_matched[track_idx])
                continue;

            auto &track = fused_detections_[track_idx];

            // Use EKF predicted position for association
            geometry_msgs::msg::Point predicted_pos;
            if (track.ekf_initialized)
            {
                // Predict to current time
                double dt = current_time - track.last_update_time;
                track.ekf.predict(dt);
                predicted_pos = track.ekf.getPosition();
            }
            else
            {
                predicted_pos = track.pose.position;
            }

            double distance = calculateDistance2D(cam_point, predicted_pos);
            if (distance < best_distance)
            {
                best_distance = distance;
                best_track_idx = track_idx;
            }
        }

        if (best_track_idx >= 0)
        {
            // Associate camera detection with this track
            auto &track = fused_detections_[best_track_idx];

            // Camera measurement noise, higher uncertainty than LiDAR
            Eigen::Matrix2d R_camera;
            R_camera.setZero();
            R_camera(0, 0) = 0.5; // 50cm std dev in x
            R_camera(1, 1) = 0.5; // 50cm std dev in y

            // Update EKF with new measurement
            if (!track.ekf_initialized)
            {
                track.ekf.initialize(cam_point, current_time);
                track.ekf_initialized = true;
            }
            else
            {
                double dt = current_time - track.last_update_time;
                track.ekf.predict(dt);
                track.ekf.updateCamera(cam_point, R_camera);
            }

            // Try to associate with LiDAR
            double min_lidar_distance = 1.0; // meters
            int best_lidar_idx = -1;

            for (size_t lidar_idx = 0; lidar_idx < current_lidar_detections_.size(); ++lidar_idx)
            {
                geometry_msgs::msg::Point lidar_point = transformLidarToBaseLink(current_lidar_detections_[lidar_idx], stamp);
                lidar_point.z = 0.0;

                double lidar_distance = calculateDistance2D(track.ekf.getPosition(), lidar_point);
                if (lidar_distance < min_lidar_distance)
                {
                    min_lidar_distance = lidar_distance;
                    best_lidar_idx = lidar_idx;
                }
            }

            if (best_lidar_idx >= 0)
            {
                // Update with LiDAR measurement, more accurate
                geometry_msgs::msg::Point lidar_point = transformLidarToBaseLink(current_lidar_detections_[best_lidar_idx], stamp);
                lidar_point.z = 0.0;

                Eigen::Matrix2d R_lidar;
                R_lidar.setZero();
                R_lidar(0, 0) = 0.1; // 10cm std dev in x
                R_lidar(1, 1) = 0.1; // 10cm std dev in y

                // Update EKF with LiDAR measurement
                track.ekf.updateLidar(lidar_point, R_lidar);
                track.has_lidar_detection = true;

                std::cout << "Also associated LiDAR detection with track " << track.track_id << " at distance " << min_lidar_distance << " m" << std::endl;
            }

            // Update track with EKF estimates
            track.pose.position = track.ekf.getPosition();
            track.velocity = track.ekf.getVelocity();
            track.confidence = cam_detection.results.empty() ? 0.5f : cam_detection.results[0].hypothesis.score;
            track.has_camera_detection = true;
            track.timestamp = stamp;
            track.last_update_time = current_time;

            camera_matched[cam_idx] = true;
            track_matched[best_track_idx] = true;

            std::cout << "Associated camera detection " << cam_idx << " with existing track " << track.track_id << " at distance " << best_distance << " m" << std::endl;
        }
    }

    // Create new tracks for unmatched camera detections
    for (size_t cam_idx = 0; cam_idx < current_camera_detections_.size(); ++cam_idx)
    {
        if (camera_matched[cam_idx])
            continue;

        const auto &cam_detection = current_camera_detections_[cam_idx];

        FusedDetection new_track;
        new_track.track_id = next_track_id_++;
        new_track.has_camera_detection = true;
        new_track.has_lidar_detection = false;
        new_track.confidence = cam_detection.results.empty() ? 0.5f : cam_detection.results[0].hypothesis.score;
        new_track.timestamp = stamp;
        new_track.last_update_time = current_time;

        double estimated_distance = estimateDistanceFromBbox(cam_detection);
        geometry_msgs::msg::Point cam_point = transformCameraToBaseLink(cam_detection, estimated_distance, stamp);
        cam_point.z = 0.0;

        new_track.ekf.initialize(cam_point, current_time);
        new_track.ekf_initialized = true;
        new_track.pose.position = cam_point;
        new_track.velocity = geometry_msgs::msg::Vector3();

        fused_detections_.push_back(new_track);
    }

    // Remove old tracks that haven't been updated
    auto current_ros_time = stamp;
    fused_detections_.erase(
        std::remove_if(fused_detections_.begin(), fused_detections_.end(),
                       [this, current_ros_time](const FusedDetection &detection)
                       {
                           double age = (current_ros_time - detection.timestamp).seconds();
                           return age > track_timeout_;
                       }),
        fused_detections_.end());

    std::cout << "EKF tracking: " << fused_detections_.size() << " active tracks" << std::endl;
}

geometry_msgs::msg::Point SensorFusion::transformCameraToBaseLink(const vision_msgs::msg::Detection2D &detection, double estimated_distance, const rclcpp::Time &stamp)
{
    geometry_msgs::msg::Point point;

    try
    {
        // Get transform from camera frame to base_link
        geometry_msgs::msg::TransformStamped transform_stamped;
        transform_stamped = tf_buffer_.lookupTransform("base_link", "camera_link", stamp);

        // Create a point in camera frame
        geometry_msgs::msg::PointStamped camera_point;
        camera_point.header.frame_id = "camera_link";
        camera_point.header.stamp = stamp;

        // Convert pixel coordinates to camera coordinates
        double pixel_x = detection.bbox.center.position.x;
        double pixel_y = detection.bbox.center.position.y;

        // Convert pixel coordinates to normalized coordinates
        double norm_x = (pixel_x - cx_) / fx_;
        double norm_y = (pixel_y - cy_) / fy_;

        // Project to 3D using estimated distance (X=forward, Y=left/right, Z=up/down)
        camera_point.point.x = estimated_distance;           // Forward = positive X
        camera_point.point.y = -norm_x * estimated_distance; // Left = positive Y (negative because right in image = negative Y)
        camera_point.point.z = -norm_y * estimated_distance; // Up = positive Z (negative because down in image = negative Z)

        // Transform to base_link frame
        geometry_msgs::msg::PointStamped base_link_point;
        tf2::doTransform(camera_point, base_link_point, transform_stamped);

        point = base_link_point.point;

        std::cout << "Detection: pixel(" << pixel_x << "," << pixel_y << ") -> norm(" << norm_x << "," << norm_y << ") -> camera(" 
                  << camera_point.point.x << "," << camera_point.point.y << "," << camera_point.point.z << ") -> base_link(" 
                  << point.x << "," << point.y << "," << point.z << ")" << std::endl;
    }
    catch (tf2::TransformException &ex)
    {
        std::cout << "Could not transform camera to base_link: " << ex.what() << std::endl;

        // Fallback to simple projection if transform fails
        double pixel_x = detection.bbox.center.position.x;
        double pixel_y = detection.bbox.center.position.y;

        double norm_x = (pixel_x - cx_) / fx_;
        double norm_y = (pixel_y - cy_) / fy_;

        // Use X=forward, Y=left/right, Z=up/down convention
        point.x = estimated_distance;           // Forward
        point.y = -norm_x * estimated_distance; // Left/right
        point.z = -norm_y * estimated_distance; // Up/down
    }

    return point;
}
geometry_msgs::msg::Point SensorFusion::transformLidarToBaseLink(const geometry_msgs::msg::Point &lidar_point, const rclcpp::Time &stamp)
{
    geometry_msgs::msg::Point point;

    try
    {
        // Get transform from laser frame to base_link
        geometry_msgs::msg::TransformStamped transform_stamped;
        transform_stamped = tf_buffer_.lookupTransform("base_link", "laser", stamp);

        // Create a point in laser frame
        geometry_msgs::msg::PointStamped laser_point;
        laser_point.header.frame_id = "laser";
        laser_point.header.stamp = stamp;
        laser_point.point = lidar_point;

        // Transform to base_link frame
        geometry_msgs::msg::PointStamped base_link_point;
        tf2::doTransform(laser_point, base_link_point, transform_stamped);

        point = base_link_point.point;
        
        std::cout << "Transformed LiDAR point (" << lidar_point.x << ", " << lidar_point.y << ", " << lidar_point.z << ") to base_link ("
                  << point.x << ", " << point.y << ", " << point.z << ")" << std::endl;
    }
    catch (tf2::TransformException &ex)
    {
        std::cout << "Could not transform LiDAR to base_link: " << ex.what() << std::endl;

        // Fallback - assume LiDAR is already in base_link frame
        point = lidar_point;
    }

    return point;
}

// Estimate distance from camera based on bounding box size
double SensorFusion::estimateDistanceFromBbox(const vision_msgs::msg::Detection2D &detection)
{
    // Assume average person height is 1.7m and use bounding box height to estimate distance
    const double avg_person_height = 1.7; // meters
    const double min_distance = 0.5;      // minimum reasonable distance
    const double max_distance = 10.0;     // maximum reasonable distance

    double bbox_height_pixels = detection.bbox.size_y;

    if (bbox_height_pixels <= 0)
    {
        return 2.0; // fallback distance
    }

    // Simple pinhole camera model: distance = (focal_length * real_height) / pixel_height
    double estimated_distance = (fy_ * avg_person_height) / bbox_height_pixels;

    // Clamp to reasonable range
    estimated_distance = std::max(min_distance, std::min(max_distance, estimated_distance));

    std::cout << "Estimated distance " << estimated_distance << " m from bbox height " << bbox_height_pixels << " pixels" << std::endl;

    return estimated_distance;
}

// Calculate 2D distance between two points
double SensorFusion::calculateDistance2D(const geometry_msgs::msg::Point &p1, const geometry_msgs::msg::Point &p2)
{
    double dx = p1.x - p2.x;
    double dy = p1.y - p2.y;
    return sqrt(dx * dx + dy * dy);
}
