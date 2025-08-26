#include "pedestrian_fusion/lidar_processor.hpp"

// LidarProcessor::LidarProcessor(double eps, int min_points,
//                                double leg_diameter_min,
//                                double leg_diameter_max)
//     : dbscan_eps_(eps), dbscan_min_points_(min_points),
//       leg_diameter_min_(leg_diameter_min), leg_diameter_max_(leg_diameter_max) {}

std::vector<geometry_msgs::msg::Point> LidarProcessor::detectLegs(const sensor_msgs::msg::LaserScan& scan)
{
    // std::vector<geometry_msgs::msg::Point> leg_positions;
    std::vector<geometry_msgs::msg::Point> valid_points;

    // Convert laser scan to Cartesian points
    for (size_t i = 0; i < scan.ranges.size(); ++i)
    {
        float range = scan.ranges[i];

        // Filter out invalid readings
        if (range >= scan.range_min && range <= scan.range_max && std::isfinite(range))
        {
            float angle = scan.angle_min + i * scan.angle_increment;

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
        return {};
    }

    // Cluster nearby points using DBSCAN
    // std::vector<geometry_msgs::msg::Point> clustered_points = dbscan_cluster_points(valid_points);

    return dbscanClusterPoints(valid_points);
}

std::vector<geometry_msgs::msg::Point> LidarProcessor::dbscanClusterPoints(const std::vector<geometry_msgs::msg::Point> &points)
{
    std::vector<geometry_msgs::msg::Point> leg_centroids;

    auto clusters = dbscan(points, dbscan_eps_, dbscan_min_points_);

    std::cout << "DBSCAN found " << clusters.size() << " clusters from " << points.size() << " points" << std::endl;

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

            std::cout << "Valid leg cluster found at (" << centroid.x << ", " << centroid.y << ") with " << cluster_points.size() << " points" << std::endl;
        }
    }

    return leg_centroids;
}

std::vector<std::vector<int>> LidarProcessor::dbscan(const std::vector<geometry_msgs::msg::Point> &points, double eps, int min_points)
{
    std::vector<std::vector<int>> clusters;
    std::vector<bool> visited(points.size(), false);
    std::vector<bool> clustered(points.size(), false);

    for (size_t i = 0; i < points.size(); ++i)
    {
        if (visited[i])
            continue;

        visited[i] = true;

        auto neighbors = regionQuery(points, i, eps);
        if ((int)neighbors.size() < min_points)
        {
            continue; // Point is noise
        }

        // Create new cluster
        std::vector<int> cluster;
        cluster.push_back(i);
        clustered[i] = true;

        for (size_t j = 0; j < neighbors.size(); ++j)
        {
            int neighbor_idx = neighbors[j];

            if (!visited[neighbor_idx])
            {
                visited[neighbor_idx] = true;
                auto neighbor_neighbors = regionQuery(points, neighbor_idx, eps);
                if ((int)neighbor_neighbors.size() >= min_points)
                {
                    neighbors.insert(neighbors.end(), neighbor_neighbors.begin(), neighbor_neighbors.end());
                }
            }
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

std::vector<int> LidarProcessor::regionQuery(const std::vector<geometry_msgs::msg::Point> &points, int point_idx, double eps)
{
    std::vector<int> neighbors;

    for (size_t i = 0; i < points.size(); ++i)
    {
        if (i == static_cast<size_t>(point_idx))
            continue;

        double dist = calculateDistance2D(points[point_idx], points[i]);
        if (dist <= eps)
        {
            neighbors.push_back(i);
        }
    }
    return neighbors;
}

bool LidarProcessor::isLegCluster(const std::vector<geometry_msgs::msg::Point> &cluster)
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
            double dist = calculateDistance2D(cluster[i], cluster[j]);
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

geometry_msgs::msg::Point LidarProcessor::clusterCentroid(const std::vector<geometry_msgs::msg::Point> &cluster)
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

double LidarProcessor::calculateDistance2D(const geometry_msgs::msg::Point &p1, const geometry_msgs::msg::Point &p2)
{
    double dx = p1.x - p2.x;
    double dy = p1.y - p2.y;
    return sqrt(dx * dx + dy * dy);
}
