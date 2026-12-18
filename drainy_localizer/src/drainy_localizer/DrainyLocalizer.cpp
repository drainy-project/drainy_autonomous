// Copyright 2026 Intelligent Robotics Lab

#include <cmath>

#include "drainy_localizer/DrainyLocalizer.hpp"

namespace easynav
{
    using std::placeholders::_1;
    using namespace std::chrono_literals;

    DrainyLocalizer::DrainyLocalizer()
    {
        NavState::register_printer<nav_msgs::msg::Odometry>(
            [](const nav_msgs::msg::Odometry & odom) {
            std::ostringstream ret;
            double x = odom.pose.pose.position.x;
            double y = odom.pose.pose.position.y;
            double z = odom.pose.pose.position.z;

            tf2::Quaternion q(
                odom.pose.pose.orientation.x,
                odom.pose.pose.orientation.y,
                odom.pose.pose.orientation.z,
                odom.pose.pose.orientation.w);

            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

            ret << "{" << rclcpp::Time(odom.header.stamp).seconds() << "} Odometry with pose: (x: " <<
                x << ", y: " << y << ", z: " << z << ", yaw: " << yaw << ")";
            return ret.str();
            });
    }

    DrainyLocalizer::~DrainyLocalizer(){}

    void DrainyLocalizer::on_initialize()
    {

        auto node = get_node();
        const std::string & plugin_name = this->get_plugin_name();

        double x_init = 0.0, y_init = 0.0, z_init = 0.0, yaw_init = 0.0;

        node->declare_parameter(plugin_name + ".initial_pose.x", x_init);
        node->declare_parameter(plugin_name + ".initial_pose.y", y_init);
        node->declare_parameter(plugin_name + ".initial_pose.z", z_init);
        node->declare_parameter(plugin_name + ".initial_pose.yaw", yaw_init);
        node->declare_parameter(plugin_name + ".odom_topic", odom_topic_);
        node->declare_parameter(plugin_name + ".vision_source_topic", vision_source_topic_);
        node->declare_parameter(plugin_name + ".vision_pose_topic", vision_pose_topic_);
        node->declare_parameter(plugin_name + ".vision_max_speed", vision_max_speed_);
        node->declare_parameter(plugin_name + ".vision_jump_margin", vision_jump_margin_);
        node->declare_parameter(plugin_name + ".vision_max_reject_time", vision_max_reject_time_);
        node->declare_parameter(plugin_name + ".vision_gravity_align", vision_gravity_align_);

        node->get_parameter(plugin_name + ".initial_pose.x", x_init);
        node->get_parameter(plugin_name + ".initial_pose.y", y_init);
        node->get_parameter(plugin_name + ".initial_pose.z", z_init);
        node->get_parameter(plugin_name + ".initial_pose.yaw", yaw_init);
        node->get_parameter(plugin_name + ".odom_topic", odom_topic_);
        node->get_parameter(plugin_name + ".vision_source_topic", vision_source_topic_);
        node->get_parameter(plugin_name + ".vision_pose_topic", vision_pose_topic_);
        node->get_parameter(plugin_name + ".vision_max_speed", vision_max_speed_);
        node->get_parameter(plugin_name + ".vision_jump_margin", vision_jump_margin_);
        node->get_parameter(plugin_name + ".vision_max_reject_time", vision_max_reject_time_);
        node->get_parameter(plugin_name + ".vision_gravity_align", vision_gravity_align_);

        RCLCPP_INFO(node->get_logger(), "%s plugin has been initialized", plugin_name.c_str());

        auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();

        // Drone odometry (autopilot estimate): this is the pose inserted into EasyNav.
        odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
            odom_topic_, qos,
            [this](nav_msgs::msg::Odometry::UniquePtr msg) {
                odom_msg_ = *msg;
                has_odom_ = true;
                last_input_time_ = odom_msg_.header.stamp;
                odom_pub_->publish(odom_msg_);
            });
        RCLCPP_INFO(node->get_logger(), "Robot pose taken from %s", odom_topic_.c_str());

        // LiDAR odometry (GenZ-ICP): sent to the autopilot as external vision.
        if (!vision_pose_topic_.empty()) {
            vision_pose_pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(
                vision_pose_topic_, 10);
            vision_source_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
                vision_source_topic_, qos,
                [this](nav_msgs::msg::Odometry::UniquePtr msg) {
                    publish_vision_pose(*msg);
                });
            RCLCPP_INFO(node->get_logger(), "Odometry from %s sent as external vision to %s",
                vision_source_topic_.c_str(), vision_pose_topic_.c_str());
        }

        path_pub_ = node->create_publisher<nav_msgs::msg::Path>(
            node->get_name() + std::string("/") + plugin_name + "/trajectory", 10);

        odom_pub_ = node->create_publisher<nav_msgs::msg::Odometry>(
            node->get_name() + std::string("/") + plugin_name + "/odometry", 10);

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(get_node());

        set_init_pose(x_init, y_init, z_init, yaw_init);
    }

    void DrainyLocalizer::publish_vision_pose(const nav_msgs::msg::Odometry & odom)
    {
        if (!vision_pose_pub_) {
            return;
        }

        const auto & p = odom.pose.pose.position;
        const auto & q = odom.pose.pose.orientation;
        for (double v : {p.x, p.y, p.z, q.x, q.y, q.z, q.w}) {
            if (!std::isfinite(v)) {
                return;
            }
        }

        // The odometry may jump for a moment when the sensor only sees a flat wall. A pose that
        // would need an impossible speed is not sent, unless the jump lasts too long.
        const rclcpp::Time stamp(odom.header.stamp, RCL_ROS_TIME);
        if (vision_max_speed_ > 0.0 && has_last_vision_) {
            const double dt = (stamp - last_vision_stamp_).seconds();
            const double distance = std::hypot(
                p.x - last_vision_position_.x, p.y - last_vision_position_.y,
                p.z - last_vision_position_.z);
            if (dt >= 0.0 && dt < vision_max_reject_time_ &&
                distance > vision_max_speed_ * dt + vision_jump_margin_)
            {
                RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                    "Odometry jump of %.2f m in %.2f s: not sent as external vision",
                    distance, dt);
                return;
            }
        }
        last_vision_stamp_ = stamp;
        last_vision_position_ = p;
        has_last_vision_ = true;

        // The odometry starts at the pose that the robot has on the ground, which is not level.
        // Its roll and pitch with respect to gravity come from the attitude of the autopilot
        // and are refined until the robot starts to move.
        tf2::Quaternion q_src(q.x, q.y, q.z, q.w);
        const tf2::Vector3 p_src(p.x, p.y, p.z);
        tf2::Quaternion alignment = tf2::Quaternion::getIdentity();
        if (vision_gravity_align_) {
            if (!align_frozen_) {
                if (!has_odom_) {
                    return;
                }
                const bool at_start = p_src.length() < vision_align_distance_;
                if (at_start || align_samples_ == 0) {
                    tf2::Quaternion q_attitude;
                    tf2::fromMsg(odom_msg_.pose.pose.orientation, q_attitude);
                    double roll, pitch, yaw;
                    tf2::Matrix3x3(q_attitude * q_src.inverse()).getRPY(roll, pitch, yaw);
                    ++align_samples_;
                    const double gain = 1.0 / std::min(align_samples_, 20);
                    align_roll_ += gain * (roll - align_roll_);
                    align_pitch_ += gain * (pitch - align_pitch_);
                }
                if (!at_start) {
                    align_frozen_ = true;
                    RCLCPP_INFO(get_node()->get_logger(),
                        "External vision aligned with gravity: roll %.2f deg, pitch %.2f deg",
                        align_roll_ * 180.0 / M_PI, align_pitch_ * 180.0 / M_PI);
                }
            }
            alignment.setRPY(align_roll_, align_pitch_, 0.0);
        }
        const tf2::Vector3 p_aligned = tf2::quatRotate(alignment, p_src);
        const tf2::Quaternion q_aligned = (alignment * q_src).normalized();

        const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();
        geometry_msgs::msg::PoseStamped vision;
        vision.header.stamp = odom.header.stamp;
        vision.header.frame_id = tf_info.map_frame;
        vision.pose.position.x = p_aligned.x();
        vision.pose.position.y = p_aligned.y();
        vision.pose.position.z = p_aligned.z();
        vision.pose.orientation = tf2::toMsg(q_aligned);
        vision_pose_pub_->publish(vision);

        // Frame of the odometry (and of its point cloud map) in the map frame
        const std::string & source_frame = odom.header.frame_id;
        if (!source_frame.empty() && source_frame != tf_info.map_frame &&
            source_frame != tf_info.odom_frame)
        {
            geometry_msgs::msg::TransformStamped tf_msg;
            tf_msg.header.stamp = odom.header.stamp;
            tf_msg.header.frame_id = tf_info.map_frame;
            tf_msg.child_frame_id = source_frame;
            tf_msg.transform.rotation = tf2::toMsg(alignment);
            RTTFBuffer::getInstance()->setTransform(tf_msg, "easynav", false);
            tf_broadcaster_->sendTransform(tf_msg);
        }
    }

    void DrainyLocalizer::set_init_pose(double x, double y, double z, double yaw)
    {
        RCLCPP_INFO(get_node()->get_logger(), "Set init_position");

        init_pose_.position.x = x;
        init_pose_.position.y = y;
        init_pose_.position.z = z;

        tf2::Quaternion q;
        q.setRPY(0, 0, yaw);

        init_pose_.orientation.x = q.x();
        init_pose_.orientation.y = q.y();
        init_pose_.orientation.z = q.z();
        init_pose_.orientation.w = q.w();
    }

    void DrainyLocalizer::printTransform(const tf2::Transform & tf)
    {
        const tf2::Vector3 & origin = tf.getOrigin();
        const tf2::Quaternion & rot = tf.getRotation();

        std::cerr << "Translation: ["
                    << origin.x() << ",\n "
                    << origin.y() << ",\n "
                    << origin.z() << "]\n";

        std::cerr << "Rotation (quaternion): [\n"
                    << rot.x() << ",\n"
                    << rot.y() << ",\n"
                    << rot.z() << ",\n"
                    << rot.w() << "]\n";
    }

    void
    DrainyLocalizer::init_odom()
    {
        tf2::Vector3 pose(init_pose_.position.x, 
                         init_pose_.position.y, 
                         init_pose_.position.z);

        double roll, pitch, yaw;
        tf2::Quaternion q_odom(init_pose_.orientation.x,
                              init_pose_.orientation.y,
                              init_pose_.orientation.z,
                              init_pose_.orientation.w);
        tf2::Matrix3x3(q_odom).getRPY(roll, pitch, yaw);
        tf2::Quaternion q;
        q.setRPY(roll, pitch, yaw);

        tf2::Transform est;
        est.setOrigin(pose);
        est.setRotation(q);
        publish_odom_TF(est);

        initialized_odom_ = true;
    }

    void
    DrainyLocalizer::publish_bf_TF(const tf2::Transform & map2bf)
    {
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = last_input_time_;
        const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();
        tf_msg.header.frame_id = tf_info.odom_frame;
        tf_msg.child_frame_id = tf_info.robot_frame;
        tf_msg.transform = tf2::toMsg(map2bf);
        RTTFBuffer::getInstance()->setTransform(tf_msg, "easynav", false);
        tf_broadcaster_->sendTransform(tf_msg);
    }

    void
    DrainyLocalizer::publish_odom_TF(const tf2::Transform & map2odom)
    {
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = last_input_time_;
        const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();
        tf_msg.header.frame_id = tf_info.map_frame;
        tf_msg.child_frame_id = tf_info.odom_frame;
        tf_msg.transform = tf2::toMsg(map2odom);
        RTTFBuffer::getInstance()->setTransform(tf_msg, "easynav", false);
        tf_broadcaster_->sendTransform(tf_msg);
    }

    tf2::Transform
    DrainyLocalizer::get_pose()
    {
        tf2::Vector3 pose(odom_msg_.pose.pose.position.x, 
                         odom_msg_.pose.pose.position.y, 
                         odom_msg_.pose.pose.position.z);

        double roll, pitch, yaw;
        tf2::Quaternion q_odom(odom_msg_.pose.pose.orientation.x,
                              odom_msg_.pose.pose.orientation.y,
                              odom_msg_.pose.pose.orientation.z,
                              odom_msg_.pose.pose.orientation.w);
        tf2::Matrix3x3(q_odom).getRPY(roll, pitch, yaw);
        tf2::Quaternion q;
        q.setRPY(roll, pitch, yaw);

        tf2::Transform est;
        est.setOrigin(pose);
        est.setRotation(q);
        return est;
    }

    nav_msgs::msg::Odometry 
    DrainyLocalizer::get_odom()
    {
        nav_msgs::msg::Odometry odom_msg;

        odom_msg.header.stamp = last_input_time_;
        const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();
        odom_msg.header.frame_id = tf_info.odom_frame;
        odom_msg.child_frame_id = tf_info.robot_frame;

        odom_tf_ = get_pose();

        odom_msg.pose.pose.position.x = odom_tf_.getOrigin().x();
        odom_msg.pose.pose.position.y = odom_tf_.getOrigin().y();
        odom_msg.pose.pose.position.z = odom_tf_.getOrigin().z();
        odom_msg.pose.pose.orientation = tf2::toMsg(odom_tf_.getRotation());

        odom_msg.twist = odom_msg_.twist;

        return odom_msg;
    }

    void DrainyLocalizer::update_rt([[maybe_unused]] NavState & nav_state)
    {
        if(!initialized_odom_)
        {
            init_odom();
            return;
        }
        
        nav_msgs::msg::Odometry odom = get_odom();
        nav_state.set("robot_pose", odom);
    }

    void DrainyLocalizer::update([[maybe_unused]] NavState & nav_state)
    {
        if(!initialized_odom_)
        {
            init_odom();
            return;
        }

        nav_msgs::msg::Odometry odom = get_odom();
        nav_state.set("robot_pose", odom);

        tf2::Transform tf;     
        tf2::fromMsg(odom.pose.pose, tf);
        publish_bf_TF(tf);

        tf2::Transform odom_tf = get_pose() * tf.inverse(); // Should be zero
        publish_odom_TF(odom_tf);

        const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();
        trajectory_.header.stamp = get_node()->now();
        trajectory_.header.frame_id = tf_info.map_frame;
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header = trajectory_.header;
        pose_stamped.pose = odom.pose.pose;
        trajectory_.poses.push_back(pose_stamped);
        path_pub_->publish(trajectory_); 
    }
} // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::DrainyLocalizer, easynav::LocalizerMethodBase)