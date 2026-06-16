#include "controllers/rtr_controller.hpp"
#include <algorithm>  // std::clamp

void RTRController::setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                            double current_x, double current_y)
{
    if (goal_received_ && control_stage != 0) {
            return; 
        }

    if (waypoints.empty()) return;

    goal_queue_.clear();
    for (const auto& p : waypoints) goal_queue_.push_back(p);

    // Skip waypoints already within reach
    while (!goal_queue_.empty()) {
        const auto& front = goal_queue_.front();
        double dx = front.x - current_x;
        double dy = front.y - current_y;
        if (std::sqrt(dx*dx + dy*dy) < dist_thresh_) {
            goal_queue_.erase(goal_queue_.begin());
        } else {
            break;
        }
    }

    if (!goal_queue_.empty()) {
        goal_x_       = goal_queue_.front().x;
        goal_y_       = goal_queue_.front().y;
        goal_theta_   = goal_queue_.front().theta;
        goal_queue_.erase(goal_queue_.begin());
        goal_received_ = true;
    } else {
        goal_received_ = false;
    }
}

geometry_msgs::msg::Twist RTRController::computeVelocityCommands(double x, double y, double theta)
{
    geometry_msgs::msg::Twist cmd;
    if (!goal_received_) return cmd;

    double dx               = goal_x_ - x;
    double dy               = goal_y_ - y;
    double target_angle     = std::atan2(dy, dx);
    double dist_error       = std::sqrt(dx*dx + dy*dy);
    double angle_error      = wrapToPi(target_angle - theta);
    double orient_ang_error = wrapToPi(goal_theta_ - theta);

    if(control_stage == 0 && first_point == true) {
        resetPID();
        control_stage = 1;
        first_point = false;
        ang_error_last_ = angle_error;
        lin_error_last_ = dist_error;
    }
    else if (control_stage == 1 && std::fabs(angle_error) < angle_thresh_) {
        control_stage = 2;
        resetPID();
        ang_error_last_ = angle_error;
        lin_error_last_ = dist_error;
    }
    else if (control_stage == 2 && dist_error < dist_thresh_) {
        control_stage = 3;
        resetPID();
        ang_error_last_ = orient_ang_error;
    }
    else if (control_stage == 3 && std::fabs(orient_ang_error) < angle_thresh_) {
        if (!goal_queue_.empty()) {
            loadNextGoal();
            control_stage = 0;
            first_point = true;
            resetPID();
            cmd.linear.x = 0;
            cmd.angular.z = 0;
            return cmd;
        }
        else {
            // IMPORTANT: If no more goals, stay in stage 0 and stop motors
            control_stage = 0;
            first_point = true;
            goal_received_ = false;
            cmd.linear.x = 0;
            cmd.angular.z = 0;
            return cmd;
        }
    }


    if (control_stage == 1) {
        // TODO - STATE 1: rotate toward target
        // There are parameters defined in rtr_controller.hpp
        // You don't have to use all of them, treat them as hints
        // hint: lin_error_sum_ relates to p gain
        //       lin_error_last_ relates to i gain
        //       for d gain, you need to calculate the derivative. dt_ also defined in the header file
        
        //PID
        // Angular error PROP TERM
        double ang_P = (Kp_ang * angle_error);
        // Angular error INT TERM
        ang_error_sum_ += (angle_error * dt_);
        double ang_I = Ki_ang * ang_error_sum_;
        // Angular error DERIV TERM
        double ang_D_dot = (angle_error - ang_error_last_) / (dt_);
        double ang_D = Kd_ang * (ang_D_dot);

        //OUTPUT
        // Rotate command output
        cmd.angular.z = ang_P + ang_I + ang_D;
        // Linear command output
        cmd.linear.x = 0.0;

        // UPDATE
        // Update state variables
        ang_error_last_ = angle_error;
        
    }
    else if (control_stage == 2) {
        // TODO - STATE 2: drive forward with heading correction
        
        // PID
        // Angular and Linear error PROP TERM
        double lin_P = (Kp_lin * dist_error);
        double ang_P = (Kp_ang * angle_error);
        // Angular and Linear error INT TERM
        lin_error_sum_ += (dist_error * dt_); 
        ang_error_sum_ += (angle_error * dt_);
        double lin_I = Ki_lin * lin_error_sum_;
        double ang_I = Ki_ang * ang_error_sum_;
        // Angularand Linear error DERIV TERM
        double lin_D_dot = (dist_error - lin_error_last_) / (dt_);
        double lin_D = Kd_lin * (lin_D_dot);
        double ang_D_dot = (angle_error - ang_error_last_) / (dt_);
        double ang_D = Kd_ang * (ang_D_dot);

        // OUTPUT
        // Rotate command output
        cmd.angular.z = ang_P + ang_I + ang_D;
        // Linear command output
        cmd.linear.x = lin_P + lin_I + lin_D;

        //UPDATE
        // Update state variables
        lin_error_last_ = dist_error;
        ang_error_last_ = angle_error;
        
    }
    else if (control_stage == 3 ) {
        // TODO - STATE 3: rotate to final orientation

        // PID
        // Angular error PROP TERM
        double ang_P = (Kp_ang * orient_ang_error);
        // Angular error INT TERM
        ang_error_sum_ += (orient_ang_error * dt_);
        double ang_I = Ki_ang * ang_error_sum_;
        // Angular error DERIV TERM
        double ang_D_dot = (orient_ang_error - ang_error_last_) / (dt_);
        double ang_D = Kd_ang * (ang_D_dot);
        
        //OUTPUT
        // Rotate command output
        cmd.angular.z = ang_P + ang_I + ang_D;
        // Linear command output
        cmd.linear.x = 0.0;

        //UPDATE
        // Update state variables
        ang_error_last_ = orient_ang_error;
    }
    
    // Safety limits
    //cmd.linear.x  = std::clamp(cmd.linear.x,  -0.4, 0.4);
    cmd.linear.x  = std::clamp(cmd.linear.x,  -0.15, 0.15);
    cmd.angular.z = std::clamp(cmd.angular.z, -0.8, 0.8);
    return cmd;
}

void RTRController::resetPID()
{
    lin_error_sum_ = lin_error_last_ = 0.0;
    ang_error_sum_ = ang_error_last_ = 0.0;
}

void RTRController::loadNextGoal()
{
    if (!goal_queue_.empty()) {
        goal_x_     = goal_queue_.front().x;
        goal_y_     = goal_queue_.front().y;
        goal_theta_ = goal_queue_.front().theta;
        goal_queue_.erase(goal_queue_.begin());
    } else {
        goal_received_ = false;
    }
}
