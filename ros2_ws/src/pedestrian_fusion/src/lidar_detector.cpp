#include "pedestrian_fusion/lidar_detector.hpp"

LidarDetector::LidarDetector()
    : dbscan_eps_(0.25), dbscan_min_points_(5),
      leg_diameter_min_(0.05), leg_diameter_max_(0.25),
      leg_separation_max_(0.8)
{
}

void LidarDetector::setParameters(double eps, int min_points, double leg_min, double leg_max)
{
    dbscan_eps_=eps;
    dbscan_min_points_ = min_points;
    leg_diameter_min_ = leg_min;
    leg_diameter_max_ = leg_max;
}

// Detect leg-like patterns from laser scan data
std::vector<geometry_msgs::msg::Point> LidarDetector::detectLegs(const sensor_msgs::msg::LaserScan::ConstSharedPtr &scan)
{
    std::vector<geometry_msgs::msg::Point> leg_positions;
    std::vector<geometry_msgs::msg::Point> valid_points;

    // Convert laser scan to Cartesian points
    for (size_t i = 0; i < scan->ranges.size(); ++i)
    {
        float range = scan->ranges[i];

        // Filter out invalid readings
        if (range >= scan->range_min && range <= scan->range_max && std::isfinite(range))
        {
            float angle = scan->angle_min + i * scan->angle_increment;

            geometry_msgs::msg::Point point;
            point.x = range * cos(angle);
            point.y = range * sin(angle);
            point.z = 0.0; // 2D LiDAR

            // Only consider points within reasonable pedestrian detection range
            if (range <= 10.0 && range >= 0.1)
            { // 10m max range, 10cm min range
                valid_points.push_back(point);
            }
        }
    }

    if (valid_points.empty())
    {
        return leg_positions;
    }

    // Cluster nearby points using DBSCAN
    std::vector<geometry_msgs::msg::Point> clustered_points = dbscanCluster(valid_points);

    return clustered_points;
}
// DBSCAN clustering algorithm for leg detection
std::vector<geometry_msgs::msg::Point> LidarDetector::dbscanCluster(const std::vector<geometry_msgs::msg::Point> &points)
{
    std::vector<geometry_msgs::msg::Point> leg_centroids;

    if (points.empty())
    {
        return leg_centroids;
    }

    // Run DBSCAN clustering
    std::vector<std::vector<int>> clusters = dbscan(points, dbscan_eps_, dbscan_min_points_);

    // RCLCPP_DEBUG(this->get_logger(), "DBSCAN found %zu clusters from %zu points", clusters.size(), points.size());

    // Process each cluster
    for (const auto &cluster_indices : clusters)
    {
        if (cluster_indices.empty())
            continue;

        // Build cluster points
        std::vector<geometry_msgs::msg::Point> cluster_points;
        for (int idx : cluster_indices)
        {
            cluster_points.push_back(points[idx]);
        }

        // Check if cluster could represent a leg
        if (isLegCluster(cluster_points))
        {
            geometry_msgs::msg::Point centroid = clusterCentroid(cluster_points);
            leg_centroids.push_back(centroid);
            // RCLCPP_DEBUG(this->get_logger(), "Valid leg cluster found at (%.2f, %.2f) with %zu points",
            //              centroid.x, centroid.y, cluster_points.size());
        }
    }

    return leg_centroids;
}

// DBSCAN algorithm implementation
std::vector<std::vector<int>> LidarDetector::dbscan(const std::vector<geometry_msgs::msg::Point> &points, double eps, int min_points)
{
    std::vector<std::vector<int>> clusters;
    std::vector<bool> visited(points.size(), false);
    std::vector<bool> clustered(points.size(), false);

    for (size_t i = 0; i < points.size(); ++i)
    {
        if (visited[i])
            continue;

        visited[i] = true;

        // Find neighbors within eps distance
        std::vector<int> neighbors = regionQuery(points, i, eps);

        // If not enough neighbors, mark as noise
        if (static_cast<int>(neighbors.size()) < min_points)
        {
            continue; // Point is noise
        }

        // Create new cluster
        std::vector<int> cluster;
        cluster.push_back(i);
        clustered[i] = true;

        // Expand cluster
        for (size_t j = 0; j < neighbors.size(); ++j)
        {
            int neighbor_idx = neighbors[j];

            if (!visited[neighbor_idx])
            {
                visited[neighbor_idx] = true;

                // Find neighbors of this neighbor
                std::vector<int> neighbor_neighbors = regionQuery(points, neighbor_idx, eps);

                // If enough neighbors, merge with current neighbors
                if (static_cast<int>(neighbor_neighbors.size()) >= min_points)
                {
                    neighbors.insert(neighbors.end(), neighbor_neighbors.begin(), neighbor_neighbors.end());
                }
            }

            // If not yet clustered, add to current cluster
            if (!clustered[neighbor_idx])
            {
                cluster.push_back(neighbor_idx);
                clustered[neighbor_idx] = true;
            }
        }

        if (!cluster.empty())
        {
            clusters.push_back(cluster);
        }
    }

    return clusters;
}

// Find all points within eps distance of a given point
std::vector<int> LidarDetector::regionQuery(const std::vector<geometry_msgs::msg::Point> &points, int point_idx, double eps)
{
    std::vector<int> neighbors;

    for (size_t i = 0; i < points.size(); ++i)
    {
        if (i == static_cast<size_t>(point_idx))
            continue;

        double dist = calculateDistance(points[point_idx], points[i]);
        if (dist <= eps)
        {
            neighbors.push_back(i);
        }
    }

    return neighbors;
}

// Check if a cluster of points could represent a leg
bool LidarDetector::isLegCluster(const std::vector<geometry_msgs::msg::Point> &cluster)
{
    if (cluster.size() < 2)
        return false; // Need at least 2 points

    // Calculate cluster statistics
    double max_dist = 0.0;
    double min_x = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest();
    double min_y = std::numeric_limits<double>::max();
    double max_y = std::numeric_limits<double>::lowest();

    // Find bounding box and maximum internal distance
    for (size_t i = 0; i < cluster.size(); ++i)
    {
        min_x = std::min(min_x, cluster[i].x);
        max_x = std::max(max_x, cluster[i].x);
        min_y = std::min(min_y, cluster[i].y);
        max_y = std::max(max_y, cluster[i].y);

        for (size_t j = i + 1; j < cluster.size(); ++j)
        {
            double dist = calculateDistance(cluster[i], cluster[j]);
            max_dist = std::max(max_dist, dist);
        }
    }

    // Check cluster size constraints
    double width = max_x - min_x;
    double height = max_y - min_y;
    double cluster_diameter = std::max(width, height);

    // Leg should be roughly circular and within size limits
    bool size_valid = (cluster_diameter >= leg_diameter_min_ && cluster_diameter <= leg_diameter_max_);

    // Check aspect ratio - legs should be roughly circular, not elongated
    double aspect_ratio = (height > 0) ? width / height : 1.0;
    bool aspect_valid = (aspect_ratio > 0.3 && aspect_ratio < 3.0); // Allow some elongation

    // Check point density - leg should have reasonable point density
    double cluster_area = width * height;
    double point_density = (cluster_area > 0) ? cluster.size() / cluster_area : 0.0;
    bool density_valid = (point_density > 5.0); // At least 5 points per square meter

    // Check distance from robot - legs should be within reasonable range
    geometry_msgs::msg::Point centroid = clusterCentroid(cluster);
    double distance_from_origin = sqrt(centroid.x * centroid.x + centroid.y * centroid.y);
    bool distance_valid = (distance_from_origin > 0.3 && distance_from_origin < 8.0); // 30cm to 8m

    return size_valid && aspect_valid && density_valid && distance_valid;
}

// Calculate centroid of a cluster
geometry_msgs::msg::Point LidarDetector::clusterCentroid(const std::vector<geometry_msgs::msg::Point> &cluster)
{
    geometry_msgs::msg::Point centroid;
    centroid.x = centroid.y = centroid.z = 0.0;

    for (const auto &point : cluster)
    {
        centroid.x += point.x;
        centroid.y += point.y;
        centroid.z += point.z;
    }

    if (!cluster.empty())
    {
        centroid.x /= cluster.size();
        centroid.y /= cluster.size();
        centroid.z /= cluster.size();
    }

    return centroid;
}

// Calculate 2D distance between two points
double LidarDetector::calculateDistance(const geometry_msgs::msg::Point& p1, const geometry_msgs::msg::Point& p2)
{
    double dx = p1.x - p2.x;
    double dy = p1.y - p2.y;
    return sqrt(dx * dx + dy * dy);
}