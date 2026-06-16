#include "planners/astar_planner.hpp"

#include <cmath>
#include <limits>

float AStarPlanner::heuristic(int x1, int y1, int x2, int y2) {
    //return std::hypot(x2 - x1, y2 - y1);
    int dx = std::abs(x1 - x2);
    int dy = std::abs(y1 - y2);
    const float D1 = 1.0f;
    const float D2 = 1.41421356f;
    return D1 * (dx + dy) + (D2 - 2.0f * D1) * std::min(dx, dy);
}

bool AStarPlanner::isLineFree(const ObstacleDistanceGrid& dist_grid, float x0, float y0, float x1, float y1)
{
    const float step = dist_grid.getResolution() * 0.5f;
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float dist = std::hypot(dx, dy);
    const float angle = std::atan2(dy, dx);

    for (float d = 0.0f; d <= dist; d += step) {
        float x = x0 + std::cos(angle) * d;
        float y = y0 + std::sin(angle) * d;
        int grid_x = static_cast<int>((x - dist_grid.getOrigin().position.x) / dist_grid.getResolution());
        int grid_y = static_cast<int>((y - dist_grid.getOrigin().position.y) / dist_grid.getResolution());
        if (!dist_grid.isCellInGrid(grid_x, grid_y) || dist_grid.getDistance(grid_x, grid_y) < 0.20f) {
            return false;
        }
    }
    return true;
}

std::vector<std::pair<int, int>> AStarPlanner::backtraceWaypoints(
    const std::unordered_map<int, int>& came_from, int goal_idx, int width) 
{
    std::vector<std::pair<int, int>> path;
    int current = goal_idx;

    while (true) {
        path.emplace_back(current % width, current / width);
        int next = came_from.at(current);
        if (next == current) break; // We found the start node!
        current = next;
    }

    std::reverse(path.begin(), path.end());
    return path;
}

bool AStarPlanner::planPath(const ObstacleDistanceGrid& dist_grid,
                            const geometry_msgs::msg::Pose2D& start,
                            const geometry_msgs::msg::Pose2D& goal,
                            mbot_interfaces::msg::Pose2DArray& path) {
    path.poses.clear();

    mbot_interfaces::msg::Pose2DArray raw_path;
    
    const float res = dist_grid.getResolution();
    const float origin_x  = dist_grid.getOrigin().position.x;
    const float origin_y  = dist_grid.getOrigin().position.y;
    const int width = dist_grid.getWidth();

    int original_goal_gx = static_cast<int>((goal.x - origin_x) / res);
    int original_goal_gy = static_cast<int>((goal.y - origin_y) / res);

    geometry_msgs::msg::Pose2D effective_goal = goal;
    if (!dist_grid.isCellInGrid(original_goal_gx, original_goal_gy) || 
        dist_grid.getOccupancy(original_goal_gx, original_goal_gy) == -1 || 
        dist_grid.getDistance(original_goal_gx, original_goal_gy) < 0.20f) 
    {
        effective_goal = findFallbackGoal(dist_grid, start, goal);
    }

    // start and goal in grid coordinates
    int start_x = static_cast<int>((start.x - origin_x) / res);
    int start_y = static_cast<int>((start.y - origin_y) / res);
    int goal_x = static_cast<int>((effective_goal.x - origin_x) / res);
    int goal_y = static_cast<int>((effective_goal.y - origin_y) / res);

    if (start_x == goal_x && start_y == goal_y) {
        return false;
    }

    // Min-priority queue
    std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<>> open;
    // Hash tables, similar to python's dict
    std::unordered_map<int, float> cost_so_far;
    std::unordered_map<int, int> came_from;

    int start_idx = toIndex(start_x, start_y, width);
    int goal_idx = toIndex(goal_x, goal_y, width);

    open.push({start_x, start_y, 0.0f, heuristic(start_x, start_y, goal_x, goal_y)});
    cost_so_far[start_idx] = 0.0f;
    came_from[start_idx] = start_idx;

    struct Offset { int x; int y; };
    const std::vector<Offset> connected_neighbors = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},  // Cardinal directions
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1} // Diagonals
    };

    while (!open.empty()) {
        AStarNode current = open.top();
        open.pop();

        int curr_idx = toIndex(current.x, current.y, width);
        if (curr_idx == goal_idx) {
            // goal reached, generate the path
            auto waypoints_idx = backtraceWaypoints(came_from, goal_idx, width);
            for (size_t i = 0; i < waypoints_idx.size(); ++i) {
                const auto& [x, y] = waypoints_idx[i];
                // generate world frame pose
                geometry_msgs::msg::Pose2D pose;
                pose.x = x * res + origin_x;
                pose.y = y * res + origin_y;
                // TODO: how do we determine the heading?
                // pose.theta = ?
                if (i < waypoints_idx.size() - 1) {
                    float next_x = waypoints_idx[i+1].first * res + origin_x;
                    float next_y = waypoints_idx[i+1].second * res + origin_y;
                    pose.theta = std::atan2(next_y - pose.y, next_x - pose.x);
                } else{
                    // For the last waypoint, we can just point it to the goal
                    pose.theta = goal.theta;
                }
                raw_path.poses.push_back(pose);
            }
            path = smoothPath(dist_grid, raw_path);
            //path = raw_path;
            return true;
        }

        for (const auto& offset : connected_neighbors) {
            int nx = current.x + offset.x;
            int ny = current.y + offset.y;
            // TODO: check neighbors, calcualte costs, then update cost_so_far, came_from, and open
            // hints: utilize dist_grid.getDistance() and dist_grid.getOccupancy()
            if (!dist_grid.isCellInGrid(nx, ny)) {
               continue;
            }
            float obstacle_dist = dist_grid.getDistance(nx, ny);
            float start_dist = dist_grid.getDistance(start_x, start_y);
            float safe_threshold = 0.18f;
            //float obstacle_penalty = 0.0f;
            float move_cost = std::hypot(offset.x, offset.y);
            float k_repulsive = 0.11f;
            float hard_limit = std::min(safe_threshold, start_dist - 0.01f);
                 if (hard_limit < 0.0f) hard_limit = 0.0f;
            //bool is_near_start = (std::abs(nx - start_x) <= 1 && std::abs(ny - start_y) <= 1);
            // if (obstacle_dist < 0.18f ) {
            //     if (is_near_start) {
            //         obstacle_penalty = 10.0f / (obstacle_dist + 0.001f); 
            //     } else {
            //         continue; 
            //     }
            // }
            //if (obstacle_dist < 0.30f ) { 
                //obstacle_penalty = k_repulsive / (obstacle_dist - 0.001f);
          //}
             
            if (obstacle_dist <= hard_limit) {
               continue; 
            }
            float obstacle_penalty = 0.0f;
            if (obstacle_dist < 0.30f) {
                float diff = 0.30f - obstacle_dist;
                obstacle_penalty = k_repulsive * (diff * diff) * 100.0f; 
                if (obstacle_dist < safe_threshold) {
                    obstacle_penalty *= 5.0f; 
                }
            }


            float new_g_cost = cost_so_far[curr_idx] + move_cost + obstacle_penalty;
            int next_idx = toIndex(nx, ny, width);
            if (cost_so_far.find(next_idx) == cost_so_far.end() || new_g_cost < cost_so_far[next_idx]) {
                cost_so_far[next_idx] = new_g_cost;
                float h_cost = heuristic(nx, ny, goal_x, goal_y);
                float f_cost = new_g_cost + h_cost;
                open.push({nx, ny, new_g_cost, f_cost});
                came_from[next_idx] = curr_idx;
            }
            //(void)nx; (void)ny;
        }
    }

    return false;
}

// geometry_msgs::msg::Pose2D AStarPlanner::findFallbackGoal(
//     const ObstacleDistanceGrid& dist_grid, 
//     const geometry_msgs::msg::Pose2D& start, 
//     const geometry_msgs::msg::Pose2D& goal) 
// {
//     const float res = dist_grid.getResolution();
//     const float origin_x = dist_grid.getOrigin().position.x;
//     const float origin_y = dist_grid.getOrigin().position.y;

//     const float dx = start.x - goal.x;
//     const float dy = start.y - goal.y;
//     const float dist = std::hypot(dx, dy);
//     const float angle = std::atan2(dy, dx);

//     float step = res * 0.5f;
    
//     for (float d = 0.0f; d <= dist; d += step) {
//         float test_x = goal.x + std::cos(angle) * d;
//         float test_y = goal.y + std::sin(angle) * d;

//         int gx = static_cast<int>((test_x - origin_x) / res);
//         int gy = static_cast<int>((test_y - origin_y) / res);

//         if (dist_grid.isCellInGrid(gx, gy)) {
//             if (dist_grid.getOccupancy(gx, gy) != -1 && 
//                 dist_grid.getDistance(gx, gy) >= inflation_radius_) 
//             {
//                 geometry_msgs::msg::Pose2D fallback;
//                 fallback.x = test_x;
//                 fallback.y = test_y;
//                 fallback.theta = goal.theta; 
//                 return fallback;
//             }
//         }
//     }
//     return start; 
// }

geometry_msgs::msg::Pose2D AStarPlanner::findFallbackGoal(
    const ObstacleDistanceGrid& dist_grid, 
    const geometry_msgs::msg::Pose2D& start, 
    const geometry_msgs::msg::Pose2D& goal) 
{
    const float res = dist_grid.getResolution();
    const float origin_x = dist_grid.getOrigin().position.x;
    const float origin_y = dist_grid.getOrigin().position.y;

    // 1. 将物理坐标转为栅格坐标
    int goal_gx = static_cast<int>((goal.x - origin_x) / res);
    int goal_gy = static_cast<int>((goal.y - origin_y) / res);

    // 2. 定义搜索范围（5x5 格子太小可以改大，比如 10x10）
    const int search_radius = 10; 
    float best_dist_to_goal = std::numeric_limits<float>::max();
    geometry_msgs::msg::Pose2D best_fallback = start; // 默认退化到起点
    bool found = false;

    // 3. 螺旋/正方形扩展搜索
    for (int r = 0; r <= search_radius; ++r) {
        for (int dx = -r; dx <= r; ++dx) {
            for (int dy = -r; dy <= r; ++dy) {
                // 只检查当前这一圈的外边框（优化性能，不重复检查内圈）
                if (std::abs(dx) != r && std::abs(dy) != r) continue;

                int tx = goal_gx + dx;
                int ty = goal_gy + dy;

                if (dist_grid.isCellInGrid(tx, ty)) {
                    float obs_dist = dist_grid.getDistance(tx, ty);
                    int occ = dist_grid.getOccupancy(tx, ty);

                    // 核心条件：不是未知区域 && 满足安全距离 (0.18f)
                    if (occ != -1 && obs_dist >= 0.18f) {
                        geometry_msgs::msg::Pose2D candidate;
                        candidate.x = tx * res + origin_x;
                        candidate.y = ty * res + origin_y;
                        candidate.theta = goal.theta;

                        // 在满足条件的点中，找离原始目标最近的
                        float d = std::hypot(candidate.x - goal.x, candidate.y - goal.y);
                        if (d < best_dist_to_goal) {
                            best_dist_to_goal = d;
                            best_fallback = candidate;
                            found = true;
                        }
                    }
                }
            }
        }
        // 一旦在当前这一圈找到了可达点，就可以停止向外扩散了（保证最近）
        if (found) return best_fallback;
    }

    // 4. 如果周围都找不到，尝试沿连线回退（最后的保险）
    return start; 
}

mbot_interfaces::msg::Pose2DArray AStarPlanner::smoothPath(
    const ObstacleDistanceGrid& dist_grid, const mbot_interfaces::msg::Pose2DArray& raw_path)
{
    mbot_interfaces::msg::Pose2DArray pruned;
    
    if (raw_path.poses.empty()) return pruned;
    if (raw_path.poses.size() <= 2) return raw_path;

    
    pruned.poses.push_back(raw_path.poses.front()); 

    size_t curr = 0;
    while (curr < raw_path.poses.size() - 1) {
        bool found_next = false;
        for (size_t next = raw_path.poses.size() - 1; next > curr; --next) {
            if (isLineFree(dist_grid, 
                           raw_path.poses[curr].x, raw_path.poses[curr].y,
                           raw_path.poses[next].x, raw_path.poses[next].y)) 
            {
                pruned.poses.push_back(raw_path.poses[next]);
                curr = next; 
                found_next = true;
                break;
            }
        }
        if (!found_next) {
            curr++;
            pruned.poses.push_back(raw_path.poses[curr]);
        }
    }

    for (size_t i = 0; i < pruned.poses.size() - 1; ++i) {
        float dx = pruned.poses[i+1].x - pruned.poses[i].x;
        float dy = pruned.poses[i+1].y - pruned.poses[i].y;
        pruned.poses[i].theta = std::atan2(dy, dx);
    }
    if (pruned.poses.size() > 1) {
        pruned.poses.back().theta = raw_path.poses.back().theta;
    }

    return pruned;
}