#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "utils.hpp"

#include <fstream>
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>
#include <optional>
#include <memory>

struct TagLocation {
    int id;
    double x;
    double y;
};

class TagTourNode : public rclcpp::Node {
public:
    TagTourNode() : Node("tag_tour_node"), current_tag_index_(0) {
        // 发布器：一个发给导航，一个直接发给底盘
        goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        loadTags("tags_found.txt");

        if (tags_.empty()) {
            RCLCPP_ERROR(this->get_logger(), "No tags found in file!");
            state_ = State::RETURNING_HOME;
        } else {
            state_ = State::MOVE_TO_TAG;
            RCLCPP_INFO(this->get_logger(), "Loaded %zu tags. Starting tour from ID: %d", tags_.size(), tags_[0].id);
        }

        // 提高频率到 10Hz (100ms)，让速度控制更平滑
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100), std::bind(&TagTourNode::controlLoop, this));
    }

private:
    enum class State { MOVE_TO_TAG, SPINNING, NEXT_TAG, RETURNING_HOME, DONE };
    State state_;
    size_t current_tag_index_;
    int spin_step_ = 0;

    std::vector<TagLocation> tags_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    void loadTags(const std::string& filename) {
        std::ifstream file(filename);
        if (!file.is_open()) return;

        std::string line;
        while (std::getline(file, line)) {
            TagLocation tag;
            if (sscanf(line.c_str(), "ID: %d | MapX: %lf | MapY: %lf", &tag.id, &tag.x, &tag.y) == 3) {
                tags_.push_back(tag);
            }
        }
        std::sort(tags_.begin(), tags_.end(), [](const TagLocation& a, const TagLocation& b) {
            return a.id < b.id;
        });
    }

    void controlLoop() {
        auto current_pose = getRobotPose();
        if (!current_pose) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Waiting for TF...");
            return;
        }

        switch (state_) {
            case State::MOVE_TO_TAG: {
                auto target = tags_[current_tag_index_];
                double dx = target.x - current_pose->x;
                double dy = target.y - current_pose->y;
                double dist = std::sqrt(dx*dx + dy*dy);
                
                // 导航去标签位置，稍微停远一点 (0.5m)
                double stop_dist = 0.5;
                double goal_x = (dist > stop_dist) ? current_pose->x + dx * ((dist - stop_dist) / dist) : current_pose->x;
                double goal_y = (dist > stop_dist) ? current_pose->y + dy * ((dist - stop_dist) / dist) : current_pose->y;
                double goal_theta = std::atan2(dy, dx);
                
                publishGoal(goal_x, goal_y, goal_theta);

                if (dist <= 0.55) {
                    RCLCPP_INFO(this->get_logger(), "Arrived at Tag %d. Starting Direct Spinning...", target.id);
                    state_ = State::SPINNING;
                    spin_step_ = 0;
                }
                break;
            }

            case State::SPINNING: {
                double angles[] = {1.57, 3.14, -1.57, 0.0}; 
                double target_yaw = angles[spin_step_];
                
                
                double angle_diff = target_yaw - current_pose->theta;
                while (angle_diff > M_PI)  angle_diff -= 2.0 * M_PI;
                while (angle_diff < -M_PI) angle_diff += 2.0 * M_PI;

                geometry_msgs::msg::Twist cmd;
                if (std::abs(angle_diff) < 0.3) { 
                    cmd.angular.z = 0.0;
                    cmd_vel_pub_->publish(cmd);
                    
                    RCLCPP_INFO(this->get_logger(), "Spin step %d reached!", spin_step_);
                    spin_step_++;
                    if (spin_step_ >= 4) state_ = State::NEXT_TAG;
                } else {
                    cmd.linear.x = 0.0;
                    cmd.angular.z = (angle_diff > 0) ? 5.0 : -5.0; 
                    cmd_vel_pub_->publish(cmd);
                    
                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                                         "Spinning to %.2f, Current: %.2f, Diff: %.2f", 
                                         target_yaw, current_pose->theta, angle_diff);
                }
                break;
            }

            case State::NEXT_TAG:
                current_tag_index_++;
                if (current_tag_index_ >= tags_.size()) {
                    RCLCPP_INFO(this->get_logger(), "All tags visited. Returning Home.");
                    state_ = State::RETURNING_HOME;
                } else {
                    state_ = State::MOVE_TO_TAG;
                }
                break;

            case State::RETURNING_HOME:
                publishGoal(0.0, 0.0, 0.0);
                if (std::sqrt(current_pose->x * current_pose->x + current_pose->y * current_pose->y) < 0.2) {
                    RCLCPP_INFO(this->get_logger(), "Mission Complete!");
                    state_ = State::DONE;
                }
                break;

            case State::DONE:
                geometry_msgs::msg::Twist stop_cmd;
                cmd_vel_pub_->publish(stop_cmd);
                break;
        }
    }

    std::optional<geometry_msgs::msg::Pose2D> getRobotPose() {
        try {
            auto tf = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
            geometry_msgs::msg::Pose2D p;
            p.x = tf.transform.translation.x;
            p.y = tf.transform.translation.y;
            p.theta = yawFromQuaternion(tf.transform.rotation);
            return p;
        } catch (const tf2::TransformException & ex) {
            return std::nullopt;
        }
    }

    void publishGoal(double x, double y, double theta) {
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp = this->now();
        msg.header.frame_id = "map";
        msg.pose.position.x = x;
        msg.pose.position.y = y;
        msg.pose.orientation = quaternionFromYaw(theta);
        goal_pub_->publish(msg);
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TagTourNode>());
    rclcpp::shutdown();
    return 0;
}