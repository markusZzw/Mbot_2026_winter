#include "obstacle_distance_grid.hpp"
#include <limits>
#include <cmath>

ObstacleDistanceGrid::ObstacleDistanceGrid()
: width_(0), height_(0), resolution_(0.05f)
{}

void ObstacleDistanceGrid::computeDistFromMap(const nav_msgs::msg::OccupancyGrid &map)
{
    width_ = map.info.width;
    height_ = map.info.height;
    resolution_ = map.info.resolution;
    origin_ = map.info.origin;

    occupancy_ = map.data;
    distances_.assign(width_ * height_, std::numeric_limits<float>::max());

    computeDistances();
}

bool ObstacleDistanceGrid::isCellInGrid(int x, int y) const
{
    return (x >= 0 && x < width_ && y >= 0 && y < height_);
}

float ObstacleDistanceGrid::getDistance(int x, int y) const
{
    if (!isCellInGrid(x, y)) return std::numeric_limits<float>::max();
    return distances_[y * width_ + x];
}

int8_t ObstacleDistanceGrid::getOccupancy(int x, int y) const
{
    if (!isCellInGrid(x, y)) return -1;  // unknown if out of bounds
    return occupancy_[y * width_ + x];
}

void ObstacleDistanceGrid::computeDistances()
{
    std::queue<GridCell> queue;

    // Step 1: Initialize queue with all occupied cells (value >= 50)
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            int idx = y * width_ + x;
            if (occupancy_[idx] >= 50) {
                distances_[idx] = 0.0f;
                queue.emplace(x, y);
            }
        }
    }

    // TODO: here we calcualte the obstable distance map distances_ based on occupancy grid
    //       we will use this obstable distance map in path planning
    //       to quickly assign costs to cells along the path
    struct Offset { int dx, dy; float cost; };
    const std::vector<Offset> neighbors = {
        {1, 0, 1.0f}, {-1, 0, 1.0f}, {0, 1, 1.0f}, {0, -1, 1.0f},
        {1, 1, 1.414f}, {1, -1, 1.414f}, {-1, 1, 1.414f}, {-1, -1, 1.414f}
    };
    while (!queue.empty()) {
        GridCell curr = queue.front();
        queue.pop();
        float curr_dist = getDistance(curr.x, curr.y);

        for (const auto& offset : neighbors) {
            int nx = curr.x + offset.dx;
            int ny = curr.y + offset.dy;

            if (isCellInGrid(nx, ny)){
                float new_dist = curr_dist + offset.cost * resolution_;
                if (new_dist < distances_[ny * width_ + nx]) {
                    distances_[ny * width_ + nx] = new_dist;
                    queue.emplace(nx, ny);
                }
            }
        }
    }
}


