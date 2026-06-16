#pragma once

#include <vector>
#include <optional>
#include <cmath>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include "obstacle_distance_grid.hpp"

class FrontierExplorer
{
public:
    FrontierExplorer() = default;

    std::optional<geometry_msgs::msg::Pose2D> selectGoal(
        const geometry_msgs::msg::Pose2D &robot_pose,
        const ObstacleDistanceGrid &dist_grid);

    void addToBlacklist(double x, double y) {
    geometry_msgs::msg::Point p;
    p.x = x; p.y = y; p.z = 0.0;
    blacklist_.push_back(p);
}
    void clearBlacklist() { blacklist_.clear(); }
    // Minimum distance (meters) to consider a frontier
    double min_frontier_distance = 0.1;

    // Clearance (meters) required around robot positions from obstacles
    double robot_clearance = 0.15;

    // Distance (meters) for clustering nearby frontiers
    double max_cluster_link_distance = 0.1;

private:
    // Detects frontier cells and returns their world coordinates
    std::vector<geometry_msgs::msg::Point> blacklist_;

    bool isBlacklisted(double x, double y) const {
        const double threshold = 0.15; 
        for (const auto& p : blacklist_) {
            if (std::hypot(x - p.x, y - p.y) < threshold) return true;
        }
        return false;
    }

    std::vector<geometry_msgs::msg::Point> detectFrontiers(
        int robot_gx, int robot_gy,
        const ObstacleDistanceGrid &dist_grid);

    // Clusters frontier points by distance threshold, returns centroids
    std::vector<geometry_msgs::msg::Point> clusterFrontiers(
        const std::vector<geometry_msgs::msg::Point> &frontiers,
        const ObstacleDistanceGrid &dist_grid);

    bool isFrontierCell(int x, int y, const ObstacleDistanceGrid &dist_grid);

    geometry_msgs::msg::Point gridToWorld(
        int x, int y,
        const ObstacleDistanceGrid &dist_grid);
};
