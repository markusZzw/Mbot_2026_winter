#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "apriltag_msgs/msg/april_tag_detection_array.hpp"
#include "frontier_explorer.hpp"
#include "obstacle_distance_grid.hpp"
#include "utils.hpp"

#include <fstream>
#include <memory>
#include <optional>
#include <cmath>
#include <map>
#include <iomanip>

class ExplorationNode : public rclcpp::Node
{
public:
    ExplorationNode()
    : Node("exploration_node")
    {
        // Publishers
        goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);

        // Subscriptions
        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map",
            rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
            std::bind(&ExplorationNode::mapCallback, this, std::placeholders::_1));
        
        tag_sub_ = this->create_subscription<apriltag_msgs::msg::AprilTagDetectionArray>(
            "/detections", 10, std::bind(&ExplorationNode::tagCallback, this, std::placeholders::_1));
        
            // Timer to run frontier selection
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0),
            std::bind(&ExplorationNode::timerCallback, this));

        tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

private:
    // Subscriptions
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<apriltag_msgs::msg::AprilTagDetectionArray>::SharedPtr tag_sub_;
    
    // Stores ID -> Map Position (std::map is always sorted by ID)
    // Stores unique IDs found; the map automatically keeps them in numerical order
    std::map<int, bool> found_tag_ids_;

    // Timer for periodic frontier selection
    rclcpp::TimerBase::SharedPtr timer_;

    // Publishers
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;

    // Data
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
    std::optional<geometry_msgs::msg::Pose2D> current_goal_;

    // Frontier detection
    FrontierExplorer frontier_explorer_;
    ObstacleDistanceGrid dist_grid_;

    // TF support
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Exploration state
    std::optional<geometry_msgs::msg::Pose2D> origin_pose_;
    bool is_returning_ = false;
    int no_frontier_count_ = 0;       // Counter for consecutive "no frontier" results
    int no_frontier_retry_ = 10;      // Give it N retries before returning to origin
    double goal_reached_threshold_ = 0.15;

    // void tagCallback(const apriltag_msgs::msg::AprilTagDetectionArray::SharedPtr msg)
    // {   
    //     }
    //     bool new_tag_found = false;

    //     for (const auto & detection : msg->detections)
    //     {
    //         int id = detection.id;

    //         // If this ID is not in our map yet, add it
    //         if (found_tag_ids_.find(id) == found_tag_ids_.end())
    //         {
    //             found_tag_ids_[id] = true;
    //             new_tag_found = true;
    //             RCLCPP_INFO(this->get_logger(), "!!! FOUND NEW TAG !!! ID: %d", id);
    //         }
    //     }

    //     // If we found a new tag this frame, print the updated sorted list
    //     if (new_tag_found)
    //     {
    //         std::string report = "Current Sorted Tag List: [ ";
    //         for (auto const& [id, found] : found_tag_ids_)
    //         {
    //             report += std::to_string(id) + " ";
    //         }
    //         report += "]";
    //         RCLCPP_INFO(this->get_logger(), "%s", report.c_str());
    //     }
    // }

void tagCallback(const apriltag_msgs::msg::AprilTagDetectionArray::SharedPtr msg)
{   
    // 如果希望回程时也记录标签，请保持注释掉下面这一行
    // if (is_returning_) return; 

    bool new_tag_found = false;

   
    const double FX = 605.7771;
    const double CX = 323.686;
    const double CY = 226.0672;
    const double TAG_SIZE = 0.1; 

    for (const auto & detection : msg->detections)
    {
        int id = detection.id;

        if (found_tag_ids_.find(id) == found_tag_ids_.end())
        {
            double dx_pix = detection.corners[1].x - detection.corners[0].x;
            double dy_pix = detection.corners[1].y - detection.corners[0].y;
            double pixel_width = std::sqrt(dx_pix * dx_pix + dy_pix * dy_pix);

            if (pixel_width < 1.0) continue; 

            
            double z_cam = (FX * TAG_SIZE) / pixel_width;
            double x_cam = ((detection.centre.x - CX) * z_cam) / FX;
            double y_cam = ((detection.centre.y - CY) * z_cam) / FX;

            try {
                geometry_msgs::msg::PoseStamped tag_camera_pose;
                tag_camera_pose.header.stamp = rclcpp::Time(0); 
                tag_camera_pose.header.frame_id = "camera";
                tag_camera_pose.pose.position.x = x_cam;
                tag_camera_pose.pose.position.y = y_cam;
                tag_camera_pose.pose.position.z = z_cam;
                tag_camera_pose.pose.orientation.w = 1.0;

                geometry_msgs::msg::PoseStamped tag_map_pose;
                tag_map_pose = tf_buffer_->transform(tag_camera_pose, "map");

                found_tag_ids_[id] = true;
                new_tag_found = true;
                std::ofstream outfile;
                outfile.open("tags_found.txt", std::ios::app); 
                if (outfile.is_open()) {
                    outfile << "ID: " << id 
                            << " | MapX: " << std::fixed << std::setprecision(3) << tag_map_pose.pose.position.x 
                            << " | MapY: " << tag_map_pose.pose.position.y 
                            << " | Dist: " << z_cam << "m" << std::endl;
                    outfile.close();
                }

                // 5. 打印到控制台
                RCLCPP_INFO(this->get_logger(), 
                    "!!! NEW TAG %d SAVED !!! Map Pose: [%.2f, %.2f]", 
                    id, tag_map_pose.pose.position.x, tag_map_pose.pose.position.y);

            } catch (tf2::TransformException &ex) {
                RCLCPP_WARN(this->get_logger(), "Tag %d TF failed: %s", id, ex.what());
                found_tag_ids_[id] = true; 
                new_tag_found = true;
            }
        }
    }

    if (new_tag_found)
    {
        std::string report = "Current Sorted Tag List: [ ";
        for (auto const& [id, _] : found_tag_ids_)
        {
            report += std::to_string(id) + " ";
        }
        report += "]";
        RCLCPP_INFO(this->get_logger(), "%s", report.c_str());
    }
}

    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        if (is_returning_) {
        return; 
    }
        latest_map_ = msg;
        dist_grid_.computeDistFromMap(*msg);
    }

    void timerCallback()
    {
        if (!latest_map_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Waiting for map...");
            return;
        }

        geometry_msgs::msg::Pose2D robot_pose;
        try {
            geometry_msgs::msg::TransformStamped tf = tf_buffer_->lookupTransform(
                "map", "base_footprint", tf2::TimePointZero);

            robot_pose.x     = tf.transform.translation.x;
            robot_pose.y     = tf.transform.translation.y;
            robot_pose.theta = yawFromQuaternion(tf.transform.rotation);
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s", ex.what());
            return;
        }

        // Latch origin on first successful pose
        if (!origin_pose_) {
            origin_pose_ = robot_pose;
            RCLCPP_INFO(this->get_logger(), "Origin: (%.2f, %.2f)", origin_pose_->x, origin_pose_->y);
            return;
        }

        // Check if current goal was reached
        if (current_goal_) {
            double dx = robot_pose.x - current_goal_->x;
            double dy = robot_pose.y - current_goal_->y;
            if (std::sqrt(dx * dx + dy * dy) <= goal_reached_threshold_) {
                RCLCPP_INFO(this->get_logger(), "Goal reached.");
                current_goal_.reset();
            } else {
                return;  // Still navigating — navigation_node replans on its own timer
            }
        }

        // Return to origin once exploration is done
        if (is_returning_) {
            double dx = robot_pose.x - origin_pose_->x;
            double dy = robot_pose.y - origin_pose_->y;
            if (std::sqrt(dx * dx + dy * dy) <= goal_reached_threshold_) {
                RCLCPP_INFO(this->get_logger(), "Returned to origin. Exploration complete.");
            }
            return;
        }

        // Select the next frontier goal
        auto goal = frontier_explorer_.selectGoal(robot_pose, dist_grid_);
        if (!goal) {
            no_frontier_count_++;
            RCLCPP_WARN(this->get_logger(), "No frontier found (%d/%d).",
                        no_frontier_count_, no_frontier_retry_);
            if (no_frontier_count_ >= no_frontier_retry_) {
                RCLCPP_INFO(this->get_logger(), "Exploration done. Returning to origin.");
                current_goal_    = origin_pose_.value();
                is_returning_    = true;
                no_frontier_count_ = 0;
                publishGoal(current_goal_.value());
            }
            return;
        }

        no_frontier_count_ = 0;
        current_goal_ = goal.value();
        RCLCPP_INFO(this->get_logger(), "New goal: (%.2f, %.2f)",
                    current_goal_->x, current_goal_->y);
        publishGoal(current_goal_.value());
    }

    void publishGoal(const geometry_msgs::msg::Pose2D& goal)
    {
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp    = this->now();
        msg.header.frame_id = "map";
        msg.pose.position.x = goal.x;
        msg.pose.position.y = goal.y;
        msg.pose.position.z = 0.0;
        msg.pose.orientation = quaternionFromYaw(goal.theta);
        goal_pub_->publish(msg);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ExplorationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
