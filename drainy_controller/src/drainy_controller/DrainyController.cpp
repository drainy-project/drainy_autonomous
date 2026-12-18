// Copyright 2026 Intelligent Robotics Lab

#include "drainy_controller/DrainyController.hpp"

namespace easynav
{
    DrainyController::DrainyController(){}

    DrainyController::~DrainyController(){}

    void DrainyController::on_initialize()
    {

        auto node = get_node();
        const std::string & plugin_name = this->get_plugin_name();

        node->declare_parameter(plugin_name + ".x_gain", x_gain_);
        node->declare_parameter(plugin_name + ".y_gain", y_gain_);
        node->declare_parameter(plugin_name + ".z_gain", z_gain_);
        node->declare_parameter(plugin_name + ".yaw_gain", yaw_gain_);
        node->declare_parameter(plugin_name + ".detection_limit", detection_limit_);
        node->declare_parameter(plugin_name + ".safety_radius", safety_radius_);
        node->declare_parameter(plugin_name + ".safety_vertical", safety_vertical_);
        node->declare_parameter(plugin_name + ".avoidance_vel", avoidance_vel_);
        node->declare_parameter(plugin_name + ".front_stop", front_stop_);
        node->declare_parameter(plugin_name + ".memory_radius", memory_radius_);
        node->declare_parameter(plugin_name + ".memory_time", memory_time_);
        node->declare_parameter(plugin_name + ".max_linear_vel", vel_lineal_max_);
        node->declare_parameter(plugin_name + ".max_vertical_vel", vel_vertical_max_);
        node->declare_parameter(plugin_name + ".max_angular_vel", vel_angular_max_);
        node->declare_parameter(plugin_name + ".yaw_limit", yaw_limit_);
        node->declare_parameter(plugin_name + ".lookahead", lookahead_);
        node->declare_parameter(plugin_name + ".convergence_limit", convergence_limit_);

        node->get_parameter(plugin_name + ".x_gain", x_gain_);
        node->get_parameter(plugin_name + ".y_gain", y_gain_);
        node->get_parameter(plugin_name + ".z_gain", z_gain_);
        node->get_parameter(plugin_name + ".yaw_gain", yaw_gain_);
        node->get_parameter(plugin_name + ".detection_limit", detection_limit_);
        node->get_parameter(plugin_name + ".safety_radius", safety_radius_);
        node->get_parameter(plugin_name + ".safety_vertical", safety_vertical_);
        node->get_parameter(plugin_name + ".avoidance_vel", avoidance_vel_);
        node->get_parameter(plugin_name + ".front_stop", front_stop_);
        node->get_parameter(plugin_name + ".memory_radius", memory_radius_);
        node->get_parameter(plugin_name + ".memory_time", memory_time_);
        node->get_parameter(plugin_name + ".max_linear_vel", vel_lineal_max_);
        node->get_parameter(plugin_name + ".max_vertical_vel", vel_vertical_max_);
        node->get_parameter(plugin_name + ".max_angular_vel", vel_angular_max_);
        node->get_parameter(plugin_name + ".yaw_limit", yaw_limit_);
        node->get_parameter(plugin_name + ".lookahead", lookahead_);
        node->get_parameter(plugin_name + ".convergence_limit", convergence_limit_);

        // A negative limit would invert std::clamp (undefined behaviour) or the safety checks
        const std::vector<std::pair<const char *, double *>> limits = {
            {"detection_limit", &detection_limit_}, {"safety_radius", &safety_radius_},
            {"safety_vertical", &safety_vertical_}, {"avoidance_vel", &avoidance_vel_},
            {"front_stop", &front_stop_}, {"memory_radius", &memory_radius_},
            {"memory_time", &memory_time_}, {"max_linear_vel", &vel_lineal_max_},
            {"max_vertical_vel", &vel_vertical_max_}, {"max_angular_vel", &vel_angular_max_},
            {"yaw_limit", &yaw_limit_}, {"lookahead", &lookahead_},
            {"convergence_limit", &convergence_limit_}};
        for (const auto & [name, value] : limits) {
            if (!std::isfinite(*value) || *value < 0.0) {
                RCLCPP_ERROR(node->get_logger(), "%s.%s is %f: it must be 0 or positive; 0 is used",
                    plugin_name.c_str(), name, *value);
                *value = 0.0;
            }
        }

        RCLCPP_INFO(node->get_logger(),
            "%s: safety_radius %.2f m, safety_vertical %.2f m, front_stop %.2f m, "
            "max_linear_vel %.2f m/s, max_vertical_vel %.2f m/s, max_angular_vel %.2f rad/s",
            plugin_name.c_str(), safety_radius_, safety_vertical_, front_stop_,
            vel_lineal_max_, vel_vertical_max_, vel_angular_max_);

        cloud_h_pub_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(
            node->get_name() + std::string("/") + plugin_name + "/cloud_detection/horizontal", 
            rclcpp::QoS(1).transient_local().reliable());

        cloud_v_pub_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(
            node->get_name() + std::string("/") + plugin_name + "/cloud_detection/vertical", 
            rclcpp::QoS(1).transient_local().reliable());

        RCLCPP_INFO(node->get_logger(), "%s plugin has been initialized", plugin_name.c_str());

    }

    void DrainyController::update_rt([[maybe_unused]] NavState & nav_state)
    {
        const auto & perceptions = nav_state.get_no_group<PointPerception>();

        const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();

        if (!nav_state.has("path") || !nav_state.has("robot_pose") || perceptions.empty()) {
            RCLCPP_DEBUG(get_node()->get_logger(), "No Path, No Points or No Robot Pose");
            return;
        }

        const auto & robot_pose = nav_state.get<nav_msgs::msg::Odometry>("robot_pose");

        const auto & filtered = PointPerceptionsOpsView(perceptions)
            .filter({-detection_limit_, -detection_limit_, -0.1,},
                {detection_limit_, detection_limit_, 0.1,})
            // In the robot frame (x forward, y left): the limits below are distances to the robot
            .fuse(tf_info.robot_frame)
            .collapse({NAN, NAN, 0.0})
            .downsample(0.1)
            .as_points();

        Eigen::Vector4f min_xy, max_xy;
        pcl::getMinMax3D(filtered, min_xy, max_xy);
        pcl::toROSMsg(filtered, cloud_h_msg_);
        cloud_h_msg_.header.frame_id = tf_info.robot_frame;
        cloud_h_msg_.header.stamp = get_node()->now();
        cloud_h_pub_->publish(cloud_h_msg_);

        const auto & z_filtered = PointPerceptionsOpsView(perceptions)
            .filter({detection_limit_ - 0.5, - 0.5, -5.0,},
                {detection_limit_ + 0.5, 0.5, 5.0,})
            .fuse(tf_info.map_frame)
            .downsample(0.1)
            .as_points();

        Eigen::Vector4f min_z, max_z;
        pcl::getMinMax3D(z_filtered, min_z, max_z);
        pcl::toROSMsg(z_filtered, cloud_v_msg_);
        cloud_v_msg_.header.frame_id = tf_info.map_frame;
        cloud_v_msg_.header.stamp = get_node()->now();
        cloud_v_pub_->publish(cloud_v_msg_);

        double height = min_z[2] + (max_z[2] - min_z[2]) / 2.0;

        // Without points in the vertical window, getMinMax3D leaves +/-FLT_MAX and the height is
        // not finite; the planner would then produce a non-finite path. Keep the current altitude.
        if (z_filtered.empty() || !std::isfinite(height)) {
            height = robot_pose.pose.pose.position.z;
        }

        if(std::abs(height) < safety_vertical_){
            RCLCPP_WARN(get_node()->get_logger(), 
                "Imminent Collision due to Narrow Height. Safety limit has been set := %lf",
                height);
            height = safety_vertical_;
            
        }
        nav_state.set("height", height);

        // If navigation is IDLE, force zero velocity
        // con un goal constante no hay necesidad

        if (nav_state.has("navigation_state")) {
            const auto nav_state_val = nav_state.get<easynav::GoalManager::State>("navigation_state");
            if (nav_state_val == easynav::GoalManager::State::IDLE) {
                cmd_vel_.header.stamp = get_node()->now();
                cmd_vel_.twist.linear.x = 0.0;
                cmd_vel_.twist.linear.z = 0.0;
                cmd_vel_.twist.angular.z = 0.0;
                nav_state.set("cmd_vel", cmd_vel_);
                return;
            }
        }

        nav_msgs::msg::Path path = nav_state.get<nav_msgs::msg::Path>("path");
        if (path.poses.empty()) {
            // RCLCPP_INFO(get_node()->get_logger(), "Path is empty, Vel will be zero.");
            cmd_vel_.header.frame_id = path.header.frame_id;
            cmd_vel_.header.stamp = get_node()->now();
            cmd_vel_.twist.linear.x = 0.0;
            cmd_vel_.twist.linear.z = 0.0;
            cmd_vel_.twist.angular.z = 0.0;
            nav_state.set("cmd_vel", cmd_vel_);
            return;
        }

        // The depth camera does not see closer than about 0.3 m nor to the sides, so an obstacle
        // that gets close leaves the cloud just before the contact. The obstacles seen around
        // the robot while it navigates (on the ground the window sees the floor) are remembered
        // in the map frame, in cells of 0.1 m, while the robot is closer than memory_radius_ to
        // them and for memory_time_ seconds after the last time that they were seen.
        const double memory_yaw = tf2::getYaw(robot_pose.pose.pose.orientation);
        const double memory_cos = std::cos(memory_yaw);
        const double memory_sin = std::sin(memory_yaw);
        const double memory_x = robot_pose.pose.pose.position.x;
        const double memory_y = robot_pose.pose.pose.position.y;
        bool front_blocked = false;
        bool left_blocked = false;
        bool right_blocked = false;
        if (front_stop_ > 0.0) {
            const rclcpp::Time memory_now = get_node()->now();
            for (const auto & point : filtered) {
                if (!std::isfinite(point.x) || !std::isfinite(point.y)) {continue;}
                const double mx = memory_x + memory_cos * point.x - memory_sin * point.y;
                const double my = memory_y + memory_sin * point.x + memory_cos * point.y;
                const long long key = static_cast<long long>(std::llround(mx * 10.0)) * 1000000LL +
                    static_cast<long long>(std::llround(my * 10.0));
                near_obstacles_[key] = {mx, my, memory_now};
            }
            for (auto it = near_obstacles_.begin(); it != near_obstacles_.end(); ) {
                const double dx = it->second.x - memory_x;
                const double dy = it->second.y - memory_y;
                if (std::hypot(dx, dy) > memory_radius_ ||
                    (memory_now - it->second.stamp).seconds() > memory_time_)
                {
                    it = near_obstacles_.erase(it);
                    continue;
                }
                // In the robot frame: x forward, y left
                const double fx = memory_cos * dx + memory_sin * dy;
                const double fy = -memory_sin * dx + memory_cos * dy;
                if (fx > 0.0 && fx < front_stop_ && std::abs(fy) < safety_radius_) {
                    front_blocked = true;
                }
                if (std::abs(fx) < safety_radius_ && fy > 0.0 && fy < front_stop_) {
                    left_blocked = true;
                }
                if (std::abs(fx) < safety_radius_ && fy < 0.0 && fy > -front_stop_) {
                    right_blocked = true;
                }
                ++it;
            }
        }


        // Limits

        double x_offset = 0.0;
        double y_offset = 0.0;
        double z_offset = 0.0;
        
        if(std::abs(min_z[2] - robot_pose.pose.pose.position.z) < safety_vertical_) {
            RCLCPP_WARN(get_node()->get_logger(), "Imminent Collision Detected in Z min level:= %lf", min_z[2]);
            z_offset = avoidance_vel_;
        }
        if(std::abs(max_z[2] - robot_pose.pose.pose.position.z) < safety_vertical_) {
            RCLCPP_WARN(get_node()->get_logger(), "Imminent Collision Detected in Z max level:= %lf", max_z[2]);
            z_offset = -avoidance_vel_;
        }

        if(std::abs(min_xy[0]) < safety_radius_) {
            RCLCPP_WARN(get_node()->get_logger(), "Imminent Collision Detected in X := %lf", min_xy[0]);
            x_offset = -avoidance_vel_;
        }
        if(0 < min_xy[1] && min_xy[1] < safety_radius_) {
            RCLCPP_WARN(get_node()->get_logger(), "Imminent Collision Detected in Y := %lf", min_xy[1]);
            x_offset = -avoidance_vel_;
            y_offset = -avoidance_vel_;
        }
        if(-safety_radius_ < min_xy[1] && min_xy[1] < 0.0) {
            RCLCPP_WARN(get_node()->get_logger(), "Imminent Collision Detected in Y := %lf", min_xy[1]);
            x_offset = -avoidance_vel_;
            y_offset = avoidance_vel_;
        }

        const auto & goal_pose = path.poses.back().pose;

        // goal unreachabled

        tf2::Quaternion robot_q(
            robot_pose.pose.pose.orientation.x,
            robot_pose.pose.pose.orientation.y,
            robot_pose.pose.pose.orientation.z,
            robot_pose.pose.pose.orientation.w);
        double robot_yaw = tf2::getYaw(robot_q);

        tf2::Quaternion goal_q(
            goal_pose.orientation.x,
            goal_pose.orientation.y,
            goal_pose.orientation.z,
            goal_pose.orientation.w);
        double goal_yaw = tf2::getYaw(goal_q);

        double ex = goal_pose.position.x - robot_pose.pose.pose.position.x;
        double ey = goal_pose.position.y - robot_pose.pose.pose.position.y;
        double ez = goal_pose.position.z - robot_pose.pose.pose.position.z;
        
        // Middle of the corridor seen from the robot (the cloud is in the robot frame)
        if(!filtered.empty() && std::isfinite(min_xy[1]) && std::isfinite(max_xy[1])){
            ey_medio_ = (max_xy[1] + min_xy[1]) / 2.0;
        } else {
            ey_medio_ = 0.0;
        }

        // The robot heads to the point of the path that is lookahead_ ahead of it, not straight
        // to the goal: the path goes around the obstacles and the goal may be behind a corner.
        double tx = ex;
        double ty = ey;
        {
            size_t closest = 0;
            double closest_distance = std::numeric_limits<double>::infinity();
            for (size_t i = 0; i < path.poses.size(); ++i) {
                const double d = std::hypot(
                    path.poses[i].pose.position.x - robot_pose.pose.pose.position.x,
                    path.poses[i].pose.position.y - robot_pose.pose.pose.position.y);
                if (d < closest_distance) {closest_distance = d; closest = i;}
            }
            size_t target = closest;
            while (target + 1 < path.poses.size() && std::hypot(
                    path.poses[target].pose.position.x - robot_pose.pose.pose.position.x,
                    path.poses[target].pose.position.y - robot_pose.pose.pose.position.y) < lookahead_)
            {
                ++target;
            }
            tx = path.poses[target].pose.position.x - robot_pose.pose.pose.position.x;
            ty = path.poses[target].pose.position.y - robot_pose.pose.pose.position.y;
        }

        double e_angle = std::atan2(ty, tx);

        double distance = std::hypot(ex, ey);

        // Always use the shortest rotation direction.
        double eyaw = std::atan2(std::sin(e_angle - robot_yaw),
                      std::cos(e_angle - robot_yaw));

        
        // Errors in the robot frame: forward to the goal and sideways to the middle of the corridor
        double forward_error = distance;
        double lateral_error = ey_medio_;
        double lateral_gain = y_gain_;

        if( distance < convergence_limit_) {
            RCLCPP_INFO(get_node()->get_logger(), "Goal is near at %lf", distance);
            eyaw = std::atan2(std::sin(goal_yaw - robot_yaw), std::cos(goal_yaw - robot_yaw));
            // Near the goal the robot goes to it: the forward error has a sign (the goal may be
            // behind the robot) and the lateral error is the one to the goal, not the one to the
            // middle of the corridor, which may be farther than the goal tolerance.
            forward_error = std::cos(robot_yaw) * ex + std::sin(robot_yaw) * ey;
            lateral_error = -std::sin(robot_yaw) * ex + std::cos(robot_yaw) * ey;
            lateral_gain = x_gain_;
        }

        if (std::abs(eyaw) > yaw_limit_ ) {
            RCLCPP_INFO(get_node()->get_logger(), "Angle error too big:= %lf", eyaw);
            cmd_vel_.header.stamp = get_node()->now();
            cmd_vel_.twist.linear.x = 0.0;
            cmd_vel_.twist.linear.y = 0.0;
            cmd_vel_.twist.linear.z = 0.0;
            const double angular_velocity = eyaw * yaw_gain_;
            cmd_vel_.twist.angular.z = std::clamp(angular_velocity,
                                                  -vel_angular_max_,
                                                  vel_angular_max_);
            nav_state.set("cmd_vel", cmd_vel_);
            return;
        }    

        // The robot only advances after its heading is within yaw_limit_.
        // Drive straight toward the point in the robot X direction.
        cmd_vel_.header.frame_id = path.header.frame_id;
        cmd_vel_.header.stamp = get_node()->now();
        cmd_vel_.twist.linear.x = std::clamp(forward_error * x_gain_ + x_offset,
                                             -vel_lineal_max_,
                                             vel_lineal_max_);
        cmd_vel_.twist.linear.y = std::clamp(lateral_error * lateral_gain + y_offset,
                                             -vel_lineal_max_,
                                             vel_lineal_max_);
        // The robot does not move towards an obstacle that is closer than front_stop_
        if (front_blocked && cmd_vel_.twist.linear.x > 0.0) {
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "Obstacle ahead closer than %.2f m: the robot does not go forward", front_stop_);
            cmd_vel_.twist.linear.x = 0.0;
        }
        if ((left_blocked && cmd_vel_.twist.linear.y > 0.0) ||
            (right_blocked && cmd_vel_.twist.linear.y < 0.0))
        {
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "Obstacle beside closer than %.2f m: the robot does not move sideways", front_stop_);
            cmd_vel_.twist.linear.y = 0.0;
        }
        cmd_vel_.twist.linear.z = std::clamp(ez * z_gain_ + z_offset,
                                        -vel_vertical_max_,
                                        vel_vertical_max_);
        const double angular_velocity = eyaw * yaw_gain_;
        cmd_vel_.twist.angular.z = std::clamp(angular_velocity,
                                                -vel_angular_max_,
                                                vel_angular_max_);
        nav_state.set("cmd_vel", cmd_vel_);
    }

} // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::DrainyController, easynav::ControllerMethodBase)