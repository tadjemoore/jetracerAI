#include "pedestrian_fusion/fusion_tracker.hpp"
#include <iostream>
#include <cmath>
#include <algorithm>

FusionTracker::FusionTracker()
    : association_threshold_(1.0), track_timeout_(3.0),
      fx_(615.0), fy_(615.0), cx_(320.0), cy_(240.0),
      next_track_id_(1)
{
}

void FusionTracker::setParameters(double association_threshold, double track_timeout, 
                                 double fx, double fy, double cx, double cy)
{
    association_threshold_ = association_threshold;
    track_timeout_ = track_timeout;
    fx_ = fx;
    fy_ = fy;
    cx_ = cx;
    cy_ = cy;
}

void FusionTracker::updateTracks(const std::vector<vision_msgs::msg::Detection2D>& camera_detections,
                                const std::vector<geometry_msgs::msg::Point>& lidar_detections,
                                double current_time)
{
    associateDetections(camera_detections, lidar_detections, current_time);
    clearOldTracks(current_time);
}

void FusionTracker::associateDetections(const std::vector<vision_msgs::msg::Detection2D>& camera_detections,
                                       const std::vector<geometry_msgs::msg::Point>& lidar_detections,
                                       double current_time)
{
    // Track which detections have been matched
    std::vector<bool> camera_matched(camera_detections.size(), false);
    std::vector<bool> track_matched(tracks_.size(), false);

    // First pass: try to match camera detections to existing tracks
    for (size_t cam_idx = 0; cam_idx < camera_detections.size(); ++cam_idx)
    {
        if (camera_matched[cam_idx]) continue;

        const auto& cam_detection = camera_detections[cam_idx];
        
        // Transform camera detection to base_link
        geometry_msgs::msg::Point cam_point = transformCameraToBaseLink(cam_detection);

        // Find closest existing track
        int best_track_idx = -1;
        double best_distance = association_threshold_;

        for (size_t track_idx = 0; track_idx < tracks_.size(); ++track_idx)
        {
            if (track_matched[track_idx]) continue;

            auto& track = tracks_[track_idx];
            
            // Calculate distance to current track position
            double distance = calculateDistance2D(cam_point, track.pose.position);
            
            if (distance < best_distance)
            {
                best_distance = distance;
                best_track_idx = track_idx;
            }
        }

        // If we found a good match, update the track
        if (best_track_idx >= 0)
        {
            camera_matched[cam_idx] = true;
            track_matched[best_track_idx] = true;
            
            auto& track = tracks_[best_track_idx];
            
            // Update track with camera detection
            track.pose.position = cam_point;
            track.confidence = camera_detections[cam_idx].results.empty() ? 0.5f : 
                             camera_detections[cam_idx].results[0].hypothesis.score;
            track.last_update_time = current_time;

            // Try to associate LiDAR detection
            for (size_t lidar_idx = 0; lidar_idx < lidar_detections.size(); ++lidar_idx)
            {
                geometry_msgs::msg::Point lidar_point = transformLidarToBaseLink(lidar_detections[lidar_idx]);
                
                double lidar_distance = calculateDistance2D(track.pose.position, lidar_point);
                
                if (lidar_distance < association_threshold_)
                {
                    // Fuse camera and LiDAR data
                    track.pose.position.x = (track.pose.position.x + lidar_point.x) / 2.0;
                    track.pose.position.y = (track.pose.position.y + lidar_point.y) / 2.0;
                    track.pose.position.z = (track.pose.position.z + lidar_point.z) / 2.0;
                    
                    // Increase confidence for fused detection
                    track.confidence = std::min(1.0, track.confidence + 0.2);
                    break;
                }
            }
        }
    }

    // Second pass: create new tracks for unmatched camera detections
    for (size_t cam_idx = 0; cam_idx < camera_detections.size(); ++cam_idx)
    {
        if (camera_matched[cam_idx]) continue;

        const auto& cam_detection = camera_detections[cam_idx];
        
        // Create new track
        FusedDetection new_track;
        new_track.track_id = next_track_id_++;
        new_track.confidence = cam_detection.results.empty() ? 0.5f : 
                              cam_detection.results[0].hypothesis.score;
        new_track.last_update_time = current_time;

        // Transform camera detection to base_link
        new_track.pose.position = transformCameraToBaseLink(cam_detection);
        
        // Initialize velocity to zero
        new_track.velocity.x = 0.0;
        new_track.velocity.y = 0.0;
        new_track.velocity.z = 0.0;

        // Initialize Kalman filter
        new_track.ekf = std::make_unique<PedestrianEKF>();
        
        tracks_.push_back(std::move(new_track));
    }
}

void FusionTracker::clearOldTracks(double current_time)
{
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
                      [this, current_time](const FusedDetection& detection)
                      {
                          double age = current_time - detection.last_update_time;
                          return age > track_timeout_;
                      }),
        tracks_.end());
}

geometry_msgs::msg::Point FusionTracker::transformCameraToBaseLink(const vision_msgs::msg::Detection2D& detection)
{
    geometry_msgs::msg::Point base_link_point;
    
    // Get pixel coordinates from detection center
    double pixel_x = detection.bbox.center.position.x;
    double pixel_y = detection.bbox.center.position.y;
    
    // Estimate distance from bounding box size
    double estimated_distance = estimateDistanceFromBbox(detection);
    
    // Convert to normalized camera coordinates
    double norm_x = (pixel_x - cx_) / fx_;
    double norm_y = (pixel_y - cy_) / fy_;
    
    // Convert to 3D camera coordinates
    double camera_x = estimated_distance;
    double camera_y = norm_x * estimated_distance;
    double camera_z = norm_y * estimated_distance;
    
    // Simple transformation assuming camera is mounted forward-facing on robot
    // In a real implementation, you'd use proper TF2 transformations
    base_link_point.x = camera_x;  // Forward
    base_link_point.y = -camera_y; // Left/right (flipped)
    base_link_point.z = camera_z;  // Up/down
    
    return base_link_point;
}

geometry_msgs::msg::Point FusionTracker::transformLidarToBaseLink(const geometry_msgs::msg::Point& lidar_point)
{
    // Simple pass-through assuming LiDAR is already in base_link frame
    // In a real implementation, you'd use proper TF2 transformations
    return lidar_point;
}

double FusionTracker::estimateDistanceFromBbox(const vision_msgs::msg::Detection2D& detection)
{
    // Estimate distance based on bounding box height
    // Assumes average person height of 1.7m
    double avg_person_height = 1.7;  // meters
    double bbox_height_pixels = detection.bbox.size_y;
    
    // Simple pinhole camera model
    if (bbox_height_pixels > 0)
    {
        double estimated_distance = (fy_ * avg_person_height) / bbox_height_pixels;
        
        // Clamp to reasonable range
        return std::max(0.5, std::min(estimated_distance, 10.0));
    }
    
    return 3.0;  // Default distance
}

double FusionTracker::calculateDistance2D(const geometry_msgs::msg::Point& p1, const geometry_msgs::msg::Point& p2)
{
    return sqrt(pow(p1.x - p2.x, 2) + pow(p1.y - p2.y, 2));
}