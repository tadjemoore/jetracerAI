#include "pedestrian_fusion/visualizer.hpp"

Visualizer::Visualizer()
    : fx_(615.0), fy_(615.0), cx_(320.0), cy_(240.0)
{
}

void Visualizer::setParameters(double fx, double fy, double cx, double cy)
{
    fx_ = fx;
    fy_ = fy;
    cx_ = cx;
    cy_ = cy;
}

void PedestrianFusionNode::drawDetections(cv::Mat &image, const std::vector<vision_msgs::msg::Detection2D> &detections)
{
    for (const auto &detection : detections)
    {
        // Extract bounding box coordinates
        int x1 = static_cast<int>(detection.bbox.center.position.x - detection.bbox.size_x / 2.0);
        int y1 = static_cast<int>(detection.bbox.center.position.y - detection.bbox.size_y / 2.0);
        int x2 = static_cast<int>(detection.bbox.center.position.x + detection.bbox.size_x / 2.0);
        int y2 = static_cast<int>(detection.bbox.center.position.y + detection.bbox.size_y / 2.0);

        // Clamp coordinates to image bounds
        x1 = std::max(0, std::min(x1, image.cols - 1));
        y1 = std::max(0, std::min(y1, image.rows - 1));
        x2 = std::max(0, std::min(x2, image.cols - 1));
        y2 = std::max(0, std::min(y2, image.rows - 1));

        // Draw bounding box rectangle (green color)
        cv::rectangle(image, cv::Point(x1, y1), cv::Point(x2, y2), cv::Scalar(0, 255, 0), 2);

        // Get confidence score
        float confidence = 0.0f;
        if (!detection.results.empty())
        {
            confidence = detection.results[0].hypothesis.score;
        }

        // Create label text
        std::string label = "Person: " + std::to_string(static_cast<int>(confidence * 100)) + "%";

        // Calculate text size for background rectangle
        int baseline = 0;
        cv::Size text_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.6, 2, &baseline);

        // Draw filled rectangle as background for text
        cv::rectangle(image,
                      cv::Point(x1, y1 - text_size.height - 10),
                      cv::Point(x1 + text_size.width, y1),
                      cv::Scalar(0, 255, 0), -1);

        // Draw text label (white color)
        cv::putText(image, label,
                    cv::Point(x1, y1 - 5),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
    }

    // Draw trajectory arrows for fused detections (once, after all bounding boxes)
     drawTrajectoryArrows(image);
}

void PedestrianFusionNode::drawTrajectoryArrows(cv::Mat &image)
{
    // RCLCPP_INFO(this->get_logger(), "Drawing trajectory arrows for %zu fused detections", fused_detections_.size());

    for (const auto &detection : fused_detections_)
    {
        // Project current position to image coordinates
        cv::Point2f current_pos = project_to_image(detection.pose.position);

        // RCLCPP_INFO(this->get_logger(), "Detection position: (%.2f, %.2f, %.2f) -> image: (%.1f, %.1f)",
        //             detection.pose.position.x, detection.pose.position.y, detection.pose.position.z,
        //             current_pos.x, current_pos.y);

        // Skip if projection failed or point is outside image
        if (current_pos.x < 0 || current_pos.y < 0 ||
            current_pos.x >= image.cols || current_pos.y >= image.rows)
        {
            // RCLCPP_WARN(this->get_logger(), "Skipping arrow - projection failed or outside image bounds");
            continue;
        }

        // Calculate speed (magnitude of velocity vector)
        double speed = sqrt(detection.velocity.x * detection.velocity.x +
                            detection.velocity.y * detection.velocity.y +
                            detection.velocity.z * detection.velocity.z);

        RCLCPP_INFO(this->get_logger(), "Velocity: (%.2f, %.2f, %.2f), Speed: %.2f m/s",
                    detection.velocity.x, detection.velocity.y, detection.velocity.z, speed);

        // Skip if speed is too low (stationary) - temporarily disabled for testing
        // if (speed < 0.01)
        // { // Very low threshold for testing
        //     //RCLCPP_INFO(this->get_logger(), "Low speed detected (%.3f m/s), creating default arrow", speed);

        //     // Create a default forward arrow for testing
        //     geometry_msgs::msg::Point future_pos;
        //     future_pos.x = detection.pose.position.x + 1.0; // 1 meter forward
        //     future_pos.y = detection.pose.position.y;
        //     future_pos.z = detection.pose.position.z;

        //     // Project future position to image coordinates
        //     cv::Point2f future_image_pos = project_to_image(future_pos);

        //     // RCLCPP_INFO(this->get_logger(), "Default future position: (%.2f, %.2f, %.2f) -> image: (%.1f, %.1f)",
        //     //             future_pos.x, future_pos.y, future_pos.z,
        //     //             future_image_pos.x, future_image_pos.y);

        //     // Skip if future projection failed
        //     if (future_image_pos.x < 0 || future_image_pos.y < 0)
        //     {
        //         RCLCPP_WARN(this->get_logger(), "Skipping default arrow - future projection failed");
        //         continue;
        //     }

        //     // Draw simple default arrow
        //     cv::Point2f direction = future_image_pos - current_pos;
        //     double length = sqrt(direction.x * direction.x + direction.y * direction.y);

        //     if (length < 20)
        //     {
        //         // Ensure minimum visible length
        //         direction.x = 50; // Default horizontal arrow
        //         direction.y = 0;
        //     }

        //     cv::Point2f arrow_end = current_pos + direction;
        //     arrow_end.x = std::max(0.0f, std::min(arrow_end.x, static_cast<float>(image.cols - 1)));
        //     arrow_end.y = std::max(0.0f, std::min(arrow_end.y, static_cast<float>(image.rows - 1)));

        //     // Draw arrow line (red color for default arrow)
        //     cv::arrowedLine(image, current_pos, arrow_end, cv::Scalar(0, 0, 255), 3, 8, 0, 0.3);

        //     // Draw text
        //     std::string speed_text = "static";
        //     cv::Point text_pos(static_cast<int>(current_pos.x + 10), static_cast<int>(current_pos.y - 10));
        //     text_pos.x = std::max(0, std::min(text_pos.x, image.cols - 80));
        //     text_pos.y = std::max(15, std::min(text_pos.y, image.rows - 5));
        //     cv::putText(image, speed_text, text_pos, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 2);

        //     RCLCPP_INFO(this->get_logger(), "Drew default arrow for static detection");
        //     continue;
        // }

        // Calculate future position based on velocity (1 second prediction)
        geometry_msgs::msg::Point future_pos;
        future_pos.x = detection.pose.position.x + detection.velocity.x;
        future_pos.y = detection.pose.position.y + detection.velocity.y;
        future_pos.z = detection.pose.position.z + detection.velocity.z;

        // Project future position to image coordinates
        cv::Point2f future_image_pos = project_to_image(future_pos);

        // RCLCPP_INFO(this->get_logger(), "Future position: (%.2f, %.2f, %.2f) -> image: (%.1f, %.1f)",
        //             future_pos.x, future_pos.y, future_pos.z,
        //             future_image_pos.x, future_image_pos.y);

        // Alternative: Draw arrow directly from velocity vector to avoid coordinate transformation issues
        // Use the velocity components to determine arrow direction in image space
        cv::Point2f velocity_direction;

        // For camera coordinates (X=forward, Y=left/right, Z=up/down):
        // - If velocity.x > 0 (moving forward), arrow should point away from camera (down in image for typical mounting)
        // - If velocity.y > 0 (moving left), arrow should point left in image
        // - We need to flip Y because image Y increases downward

        // Map 3D velocity to 2D image direction
        // Since we're looking at a person from the front/side, we mainly care about X (forward/back) and Y (left/right)
        velocity_direction.x = detection.velocity.y * 100;  // Left/right movement maps to horizontal in image
        velocity_direction.y = -detection.velocity.x * 100; // Forward movement maps to vertical in image (negative because Y increases down)

        // RCLCPP_INFO(this->get_logger(), "Velocity direction in image: (%.1f, %.1f)",
        //             velocity_direction.x, velocity_direction.y);

        // Scale by speed for arrow length
        double arrow_scale = 50.0; // pixels per m/s
        velocity_direction.x *= speed * arrow_scale / 100.0;
        velocity_direction.y *= speed * arrow_scale / 100.0;

        // Calculate arrow end point
        cv::Point2f arrow_end = current_pos + velocity_direction;

        // If the direct velocity mapping fails, try using the projected future position
        if (future_image_pos.x >= 0 && future_image_pos.y >= 0)
        {
            cv::Point2f proj_direction = future_image_pos - current_pos;
            double proj_length = sqrt(proj_direction.x * proj_direction.x + proj_direction.y * proj_direction.y);

            // RCLCPP_INFO(this->get_logger(), "Projected direction: (%.1f, %.1f), length: %.1f",
            //             proj_direction.x, proj_direction.y, proj_length);

            // Use projected direction if it's reasonable
            if (proj_length > 5.0 && proj_length < 200.0)
            {
                arrow_end = current_pos + proj_direction;
                // RCLCPP_INFO(this->get_logger(), "Using projected future position for arrow");
            }
            else
            {
                // RCLCPP_INFO(this->get_logger(), "Using direct velocity mapping for arrow");
            }
        }
        else
        {
            // RCLCPP_WARN(this->get_logger(), "Future projection failed, using direct velocity mapping");
        }

        // Clamp arrow end to image bounds
        arrow_end.x = std::max(0.0f, std::min(arrow_end.x, static_cast<float>(image.cols - 1)));
        arrow_end.y = std::max(0.0f, std::min(arrow_end.y, static_cast<float>(image.rows - 1)));

        // Calculate final arrow direction and length for display
        cv::Point2f final_direction = arrow_end - current_pos;
        double final_length = sqrt(final_direction.x * final_direction.x + final_direction.y * final_direction.y);

        // RCLCPP_INFO(this->get_logger(), "Drawing arrow from (%.1f, %.1f) to (%.1f, %.1f), length: %.1f",
        //             current_pos.x, current_pos.y, arrow_end.x, arrow_end.y, final_length);

        // Only draw if arrow has reasonable length
        if (final_length > 5.0)
        {
            // Draw arrow line (blue color for trajectory)
            cv::arrowedLine(image, current_pos, arrow_end, cv::Scalar(255, 0, 0), 3, 8, 0, 0.3);

            // Draw speed text near the arrow
            std::string speed_text = std::to_string(speed).substr(0, 4) + " m/s";
            cv::Point text_pos(static_cast<int>(current_pos.x + 10), static_cast<int>(current_pos.y - 10));

            // Ensure text position is within image bounds
            text_pos.x = std::max(0, std::min(text_pos.x, image.cols - 80));
            text_pos.y = std::max(15, std::min(text_pos.y, image.rows - 5));

            cv::putText(image, speed_text, text_pos,
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 0), 2);

            // RCLCPP_INFO(this->get_logger(), "Successfully drew trajectory arrow!");
        }
        else
        {
            // RCLCPP_WARN(this->get_logger(), "Skipping arrow - final length too short: %.1f", final_length);
        }
    }
}

cv::Point2f PedestrianFusionNode::projecToImage(const geometry_msgs::msg::Point &world_point)
{
    // Transform from base_link to camera_link frame
    try
    {
        geometry_msgs::msg::TransformStamped transform = tf_buffer_->lookupTransform(
            "camera_link", "base_link", tf2::TimePointZero);

        // Create a point in base_link frame
        geometry_msgs::msg::PointStamped base_link_point;
        base_link_point.header.frame_id = "base_link";
        base_link_point.header.stamp = this->now();
        base_link_point.point = world_point;

        // Transform to camera_link frame using tf2
        geometry_msgs::msg::PointStamped camera_point;
        tf2::doTransform(base_link_point, camera_point, transform);

        // RCLCPP_INFO(this->get_logger(), "Projection: base_link(%.2f,%.2f,%.2f) -> camera_link(%.2f,%.2f,%.2f)",
        //             world_point.x, world_point.y, world_point.z,
        //             camera_point.point.x, camera_point.point.y, camera_point.point.z);

        // Apply camera intrinsics to project to image coordinates
        // Camera frame: X=forward, Y=left/right, Z=up/down
        if (camera_point.point.x > 0.1)
        {                                                                                             // Avoid division by zero and behind camera (X=forward)
            float u = static_cast<float>((-camera_point.point.y * fx_ / camera_point.point.x) + cx_); // Y=left/right maps to u
            float v = static_cast<float>((-camera_point.point.z * fy_ / camera_point.point.x) + cy_); // Z=up/down maps to v

            // RCLCPP_INFO(this->get_logger(), "Camera intrinsics: fx=%.1f, fy=%.1f, cx=%.1f, cy=%.1f -> pixel(%.1f,%.1f)",
            //             fx_, fy_, cx_, cy_, u, v);

            return cv::Point2f(u, v);
        }
        else
        {
            // RCLCPP_WARN(this->get_logger(), "Point behind camera: x=%.2f", camera_point.point.x);
        }
    }
    catch (tf2::TransformException &ex)
    {
        // RCLCPP_WARN(this->get_logger(), "Transform exception in project_to_image: %s", ex.what());
    }

    return cv::Point2f(-1, -1); // Invalid point
}