#include "pedestrian_fusion/fusion_tracker.hpp"

FusionTracker::FusionTracker()
    : association_threshold_(1.0), track_timeout_(2.0), next_track_id_(1),
      fx_(615.0), fy_(615.0), cx_(320.0), cy_(240.0)
{
}

void FusionTracker::setParameters(double association_threshold, double track_timeout, double fx, double fy, double cx, double cy)
{
    association_threshold_ = association_threshold;
    track_timeout_ = track_timeout;
    fx_ = fx;
    fy_ = fy;
    cx_ = cx;
    cy_ = cy;
}

void FusionTracker::updateTracks(const std::vector<vision_msgs::msg::Detection2D> &camera_detections,
                          const std::vector<geometry_msgs::msg::Point> &lidar_detections,
                          double current_time)
{
    // Step 1: Associate detections
    associateDetections(camera_detections, lidar_detections, current_time);

    // Step 2: Remove old tracks
    clearOldTracks(current_time);
}

void PedestrianFusionNode::associateDetections()
{
    double current_time = this->now().seconds();

    // Association threshold for existing tracks
    const double association_threshold = 2.0; // meters

    // First pass: try to associate with existing tracks
    std::vector<bool> camera_matched(current_camera_detections_.size(), false);
    std::vector<bool> track_matched(fused_detections_.size(), false);

    for (size_t cam_idx = 0; cam_idx < current_camera_detections_.size(); ++cam_idx)
    {
        if (camera_matched[cam_idx])
            continue;

        const auto &cam_detection = current_camera_detections_[cam_idx];
        double estimated_distance = estimate_distance_from_bbox(cam_detection);
        geometry_msgs::msg::Point cam_point = transform_camera_to_base_link(cam_detection, estimated_distance);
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

            double distance = calculate_distance_2d(cam_point, predicted_pos);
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
                geometry_msgs::msg::Point lidar_point = transform_lidar_to_base_link(current_lidar_detections_[lidar_idx]);
                lidar_point.z = 0.0;

                double lidar_distance = calculate_distance_2d(track.ekf.getPosition(), lidar_point);
                if (lidar_distance < min_lidar_distance)
                {
                    min_lidar_distance = lidar_distance;
                    best_lidar_idx = lidar_idx;
                }
            }

            if (best_lidar_idx >= 0)
            {
                // Update with LiDAR measurement, more accurate
                geometry_msgs::msg::Point lidar_point = transform_lidar_to_base_link(current_lidar_detections_[best_lidar_idx]);
                lidar_point.z = 0.0;

                Eigen::Matrix2d R_lidar;
                R_lidar.setZero();
                R_lidar(0, 0) = 0.1; // 10cm std dev in x
                R_lidar(1, 1) = 0.1; // 10cm std dev in y

                // Update EKF with LiDAR measurement
                track.ekf.updateLidar(lidar_point, R_lidar);
                track.has_lidar_detection = true;

                RCLCPP_DEBUG(this->get_logger(), "Also associated LiDAR detection with track %d at distance %.2f m",
                             track.track_id, min_lidar_distance);
            }

            // Update track with EKF estimates
            track.pose.position = track.ekf.getPosition();
            track.velocity = track.ekf.getVelocity();
            track.confidence = cam_detection.results.empty() ? 0.5f : cam_detection.results[0].hypothesis.score;
            track.has_camera_detection = true;
            track.timestamp = this->now();
            track.last_update_time = current_time;

            camera_matched[cam_idx] = true;
            track_matched[best_track_idx] = true;

            RCLCPP_DEBUG(this->get_logger(), "Associated camera detection %zu with existing track %d at distance %.2f m",
                         cam_idx, track.track_id, best_distance);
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
        new_track.timestamp = this->now();
        new_track.last_update_time = current_time;

        double estimated_distance = estimate_distance_from_bbox(cam_detection);
        geometry_msgs::msg::Point cam_point = transform_camera_to_base_link(cam_detection, estimated_distance);
        cam_point.z = 0.0;

        new_track.ekf.initialize(cam_point, current_time);
        new_track.ekf_initialized = true;
        new_track.pose.position = cam_point;
        new_track.velocity = geometry_msgs::msg::Vector3();

        fused_detections_.push_back(new_track);
    }

    // Remove old tracks that haven't been updated
    auto current_ros_time = this->now();
    fused_detections_.erase(
        std::remove_if(fused_detections_.begin(), fused_detections_.end(),
                       [this, current_ros_time](const FusedDetection &detection)
                       {
                           double age = (current_ros_time - detection.timestamp).seconds();
                           return age > track_timeout_;
                       }),
        fused_detections_.end());

    RCLCPP_INFO(this->get_logger(), "EKF tracking: %zu active tracks", fused_detections_.size());
}

// Transform camera detection to base_link coordinates using TF2
geometry_msgs::msg::Point PedestrianFusionNode::transformCameraToBaseLink(const vision_msgs::msg::Detection2D &detection, double estimated_distance)
{
    geometry_msgs::msg::Point point;

    try
    {
        // Get transform from camera frame to base_link
        geometry_msgs::msg::TransformStamped transform_stamped;
        transform_stamped = tf_buffer_->lookupTransform("base_link", "camera_link", tf2::TimePointZero);

        // Create a point in camera frame
        geometry_msgs::msg::PointStamped camera_point;
        camera_point.header.frame_id = "camera_link";
        camera_point.header.stamp = this->now();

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

        RCLCPP_INFO(this->get_logger(), "Detection: pixel(%.1f,%.1f) -> norm(%.3f,%.3f) -> camera(%.2f,%.2f,%.2f) -> base_link(%.2f,%.2f,%.2f)",
                    pixel_x, pixel_y, norm_x, norm_y,
                    camera_point.point.x, camera_point.point.y, camera_point.point.z,
                    point.x, point.y, point.z);
    }
    catch (tf2::TransformException &ex)
    {
        RCLCPP_WARN(this->get_logger(), "Could not transform camera to base_link: %s", ex.what());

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

// Transform LiDAR point to base_link coordinates using TF2
geometry_msgs::msg::Point PedestrianFusionNode::transformLidarToBaseLink(const geometry_msgs::msg::Point &lidar_point)
{
    geometry_msgs::msg::Point point;

    try
    {
        // Get transform from laser frame to base_link
        geometry_msgs::msg::TransformStamped transform_stamped;
        transform_stamped = tf_buffer_->lookupTransform("base_link", "laser", tf2::TimePointZero);

        // Create a point in laser frame
        geometry_msgs::msg::PointStamped laser_point;
        laser_point.header.frame_id = "laser";
        laser_point.header.stamp = this->now();
        laser_point.point = lidar_point;

        // Transform to base_link frame
        geometry_msgs::msg::PointStamped base_link_point;
        tf2::doTransform(laser_point, base_link_point, transform_stamped);

        point = base_link_point.point;

        RCLCPP_DEBUG(this->get_logger(), "Transformed LiDAR point (%.2f, %.2f, %.2f) to base_link (%.2f, %.2f, %.2f)",
                     lidar_point.x, lidar_point.y, lidar_point.z,
                     point.x, point.y, point.z);
    }
    catch (tf2::TransformException &ex)
    {
        RCLCPP_WARN(this->get_logger(), "Could not transform LiDAR to base_link: %s", ex.what());

        // Fallback - assume LiDAR is already in base_link frame
        point = lidar_point;
    }

    return point;
}

// Estimate distance from camera based on bounding box size
double PedestrianFusionNode::estimateDistanceFromBbox(const vision_msgs::msg::Detection2D &detection)
{
    // Assume average person height is 1.7m and use bounding box height to estimate distance
    const double avg_person_height = 1.7; // meters
    const double min_distance = 0.5;      // minimum reasonable distance
    const double max_distance = 10.0;     // maximum reasonable distance

    double bbox_height_pixels = detection.bbox.size_y;

    // RCLCPP_INFO(this->get_logger(), "BBox height: %.1f pixels", bbox_height_pixels);

    if (bbox_height_pixels <= 0)
    {
        return 2.0; // fallback distance
    }

    // Simple pinhole camera model: distance = (focal_length * real_height) / pixel_height
    double estimated_distance = (fy_ * avg_person_height) / bbox_height_pixels;

    // Clamp to reasonable range
    estimated_distance = std::max(min_distance, std::min(max_distance, estimated_distance));

    RCLCPP_INFO(this->get_logger(), "Estimated distance %.2f m from bbox height %.1f pixels",
                estimated_distance, bbox_height_pixels);

    return estimated_distance;
}

// Calculate 2D distance between two points
double PedestrianFusionNode::calculateDistance2D(const geometry_msgs::msg::Point &p1, const geometry_msgs::msg::Point &p2)
{
    double dx = p1.x - p2.x;
    double dy = p1.y - p2.y;
    return sqrt(dx * dx + dy * dy);
}

// Update pedestrian tracks with current detections
// void PedestrianFusionNode::updatePedestrianTracks()
// {
//     auto current_time = this->now();

//     // Update trajectory history and calculate velocities for each fused detection
//     for (auto &detection : fused_detections_)
//     {
//         // Add current position to trajectory history
//         detection.trajectory.push_back(detection.pose);
//         detection.timestamp = current_time;

//         // Limit trajectory history to last 10 positions (for memory efficiency)
//         if (detection.trajectory.size() > 10)
//         {
//             detection.trajectory.erase(detection.trajectory.begin());
//         }

//         // Calculate velocity if we have at least 2 positions
//         if (detection.trajectory.size() >= 2)
//         {
//             auto &current_pos = detection.trajectory.back();
//             auto &previous_pos = detection.trajectory[detection.trajectory.size() - 2];

//             // Assume 100ms between trajectory points (adjust based on your update rate)
//             double dt = 0.1; // seconds

//             detection.velocity.x = (current_pos.position.x - previous_pos.position.x) / dt;
//             detection.velocity.y = (current_pos.position.y - previous_pos.position.y) / dt;
//             detection.velocity.z = 0.0;

//             // Apply simple smoothing filter to reduce noise
//             static const double alpha = 0.3; // Smoothing factor
//             if (detection.trajectory.size() >= 3)
//             {
//                 auto &prev_prev_pos = detection.trajectory[detection.trajectory.size() - 3];
//                 double prev_vx = (previous_pos.position.x - prev_prev_pos.position.x) / dt;
//                 double prev_vy = (previous_pos.position.y - prev_prev_pos.position.y) / dt;
//                 double prev_vz = 0.0;

//                 detection.velocity.x = alpha * detection.velocity.x + (1.0 - alpha) * prev_vx;
//                 detection.velocity.y = alpha * detection.velocity.y + (1.0 - alpha) * prev_vy;
//                 detection.velocity.z = 0.0;
//             }
//         }
//         else
//         {
//             // Initialize velocity to zero for new tracks
//             detection.velocity.x = 0.0;
//             detection.velocity.y = 0.0;
//             detection.velocity.z = 0.0;
//         }
//     }

//     // Publish current fused detections as tracks
//     geometry_msgs::msg::PoseArray tracks_msg;
//     tracks_msg.header.stamp = current_time;
//     tracks_msg.header.frame_id = "base_link";

//     for (const auto &detection : fused_detections_)
//     {
//         tracks_msg.poses.push_back(detection.pose);
//     }

//     pedestrian_tracks_pub_->publish(tracks_msg);
//     RCLCPP_INFO(this->get_logger(), "Published %zu pedestrian tracks", tracks_msg.poses.size());
// }