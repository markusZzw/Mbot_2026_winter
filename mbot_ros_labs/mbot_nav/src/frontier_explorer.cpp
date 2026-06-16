#include "frontier_explorer.hpp"
#include <queue>
#include <map>
#include <limits>
#include "rclcpp/rclcpp.hpp"

std::optional<geometry_msgs::msg::Pose2D> FrontierExplorer::selectGoal(
    const geometry_msgs::msg::Pose2D &robot_pose,
    const ObstacleDistanceGrid &dist_grid)
{
    // Convert robot pose to grid coordinates
    int robot_gx = static_cast<int>((robot_pose.x - dist_grid.getOrigin().position.x) / dist_grid.getResolution());
    int robot_gy = static_cast<int>((robot_pose.y - dist_grid.getOrigin().position.y) / dist_grid.getResolution());

    // Detect frontier cells
    auto raw_frontiers = detectFrontiers(robot_gx, robot_gy, dist_grid);

    if (raw_frontiers.empty()) {
        RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "No frontiers found");
        return std::nullopt;
    }

    RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "Found %zu frontier points", raw_frontiers.size());

    // Cluster frontiers by distance
    auto clustered = clusterFrontiers(raw_frontiers, dist_grid);

    // Pick the closest frontier cluster
    double closest_distance = std::numeric_limits<double>::max();
    geometry_msgs::msg::Point best_frontier;

    for (const auto& centroid : clustered) {
        if (isBlacklisted(centroid.x, centroid.y)) {
            continue; 
        }
        double dx = centroid.x - robot_pose.x;
        double dy = centroid.y - robot_pose.y;
        double distance = std::sqrt(dx * dx + dy * dy);

        // Skip if too close to robot
        if (distance < min_frontier_distance) {
            continue;
        }

        if (distance < closest_distance) {
            closest_distance = distance;
            best_frontier = centroid;
        }
    }

    // Check if we found a valid frontier
    if (closest_distance == std::numeric_limits<double>::max()) {
        RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "No valid frontiers (all too close)");
        return std::nullopt;
    }

    // Calculate heading toward the frontier
    double dx = best_frontier.x - robot_pose.x;
    double dy = best_frontier.y - robot_pose.y;
    double approach_angle = std::atan2(dy, dx);

    geometry_msgs::msg::Pose2D goal;
    goal.x = best_frontier.x;
    goal.y = best_frontier.y;
    goal.theta = approach_angle;

    return goal;
}

std::vector<geometry_msgs::msg::Point> FrontierExplorer::detectFrontiers(
    int robot_gx, int robot_gy,
    const ObstacleDistanceGrid &dist_grid)
{
    int width = dist_grid.getWidth();
    int height = dist_grid.getHeight();
    std::vector<geometry_msgs::msg::Point> frontier_points;

    // TODO: How would you define and find frontiers
    // use isFrontierCell()
    for (int x = 0; x < width; x++){       // Loops over discretetized grid of points along the height of the grid
        for (int y = 0; y < height; y++) {   // Loops over discretetized grid of points along the width of the grid
            if (isFrontierCell(x, y, dist_grid)){   // Checks to see if the grid point is a frontier point
                auto frontierPointLocation = gridToWorld(x, y, dist_grid);  // if it is a grid point, then it converts that grid point to world coordinates.
                frontier_points.push_back(frontierPointLocation);   // that frontier location is then add to frontier_points.
            }
        }
    }
    return frontier_points;
}

std::vector<geometry_msgs::msg::Point> FrontierExplorer::clusterFrontiers(
    const std::vector<geometry_msgs::msg::Point> &frontiers,
    const ObstacleDistanceGrid &dist_grid)
{
    if (frontiers.empty()) return {};
    
    std::vector<geometry_msgs::msg::Point> centroids;

    // TODO: we cluster frontiers to centroids and return the vector
    
    // CLUSTER
    // to get clusters, we need to define a distance threshold between frontier points to cluster
    // those points that are close together. Also want to keep a log of grid points we have "visited"
    // or evaluated so that we only search for unexplored areas.
    std::vector<bool> evaluated(frontiers.size(), false);
    double dist_thresh = 0.25;

    for (size_t i = 0; i < frontiers.size(); i++) {
        // we only want to make clusters of points that are close together and that we have not visited already. This ensures we dont put the same point in different clusters
        // using queue much better than brute force 
        std::vector<geometry_msgs::msg::Point> cluster;
        std::queue<size_t> good_points;

        if (evaluated[i]) {
            continue;
        }
        else {
            evaluated[i] = true;
            good_points.push(i);
        }

        while (!good_points.empty()) {
            // make new indexing variable so we can properly loop through every point and create unique clusters
            size_t index = good_points.front();
            cluster.push_back(frontiers[index]);
            good_points.pop();
            
            // now that we have a new unique cluster being made, we check all the other points and check to see which ones are within the threshold.
            // once a point is added to a cluster it is marked as evaluated so we dont count it in other clusters. 
            for (size_t j = 0; j < frontiers.size(); j++) {
                if (!evaluated[j]) {
                    double dx = frontiers[index].x - frontiers[j].x;
                    double dy = frontiers[index].y - frontiers[j].y;
                    double dist = std::sqrt(dx*dx + dy*dy);

                    if (dist < dist_thresh) {
                        good_points.push(j);
                        evaluated[j] = true;
                        
                    }
                }
            }
        }

        if (cluster.size() >= 10) {
            geometry_msgs::msg::Point centroid;
            double x_sum = 0;
            double y_sum = 0;

            for(const auto &k : cluster) {
                x_sum += k.x;
                y_sum += k.y;
            }

            centroid.x = x_sum / cluster.size();
            centroid.y = y_sum / cluster.size();
            int gx = static_cast<int>((centroid.x - dist_grid.getOrigin().position.x) / dist_grid.getResolution());
            int gy = static_cast<int>((centroid.y - dist_grid.getOrigin().position.y) / dist_grid.getResolution());

            if (dist_grid.isCellInGrid(gx, gy)) {
                if (dist_grid.getDistance(gx, gy) >= 0.12f) { 
                    centroids.push_back(centroid);
                }
            }

        }
    }

    return centroids;
}


bool FrontierExplorer::isFrontierCell(int x, int y, const ObstacleDistanceGrid &dist_grid)
{
    // Must be in bounds
    if (!dist_grid.isCellInGrid(x, y)) {
        return false;
    }

    // Must be a free cell (occupancy = 0)
    if (dist_grid.getOccupancy(x, y) >= 25 || dist_grid.getOccupancy(x, y) < 0) {
        return false;
    }

    // Must be adjacent to unknown cell (8-connectivity)
    const int dx[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int dy[8] = {0, 0, -1, 1, -1, 1, -1, 1};

    for (int i = 0; i < 8; ++i) {
        int nx = x + dx[i];
        int ny = y + dy[i];
        if (dist_grid.isCellInGrid(nx, ny)) {
            int neighbor_occ = dist_grid.getOccupancy(nx, ny);
            if (dist_grid.getOccupancy(nx, ny) == -1) {
                return true;  // Adjacent to unknown
            }
        }
    }

    return false;
}

geometry_msgs::msg::Point FrontierExplorer::gridToWorld(
    int x, int y,
    const ObstacleDistanceGrid &dist_grid)
{
    geometry_msgs::msg::Point pt;
    pt.x = dist_grid.getOrigin().position.x + (x + 0.5) * dist_grid.getResolution();
    pt.y = dist_grid.getOrigin().position.y + (y + 0.5) * dist_grid.getResolution();
    pt.z = 0.0;
    return pt;
}
