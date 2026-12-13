// Copyright 2026 Intelligent Robotics Lab

/// \file
/// \brief Declaration of the DrainyLocalizer class.

#ifndef DRAINY__LOCALIZER__DRAINYLOCALIZER_HPP_
#define DRAINY__LOCALIZER__DRAINYLOCALIZER_HPP_

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"

#include "easynav_core/LocalizerMethodBase.hpp"
#include "easynav_common/RTTFBuffer.hpp"
#include "easynav_common/types/NavState.hpp"

#include "tf2/LinearMath/Transform.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

namespace easynav
{

/**
 * @brief EasyNav localizer plugin for the Drainy robot.
 *
 * Takes the robot pose from the odometry estimated by the drone autopilot
 * (/mavros/mavros/local_position/odom by default) and exposes it to the
 * navigation system as "robot_pose". It also publishes the map -> odom and
 * odom -> base frame transforms, a copy of the odometry and the trajectory
 * followed by the robot.
 *
 * Separately, the LiDAR odometry (/genz/odometry by default) is sent to the
 * autopilot as external vision (/mavros/mavros/vision_pose/pose by default),
 * so that PX4 can fly without GPS.
 */
class DrainyLocalizer : public LocalizerMethodBase
{
    public:

    /**
     * @brief Constructor.
     *
     * Registers a printer in NavState to display nav_msgs::msg::Odometry values.
     */
    DrainyLocalizer();

    /**
     * @brief Destructor.
     */
    ~DrainyLocalizer();

    /**
     * @brief Initializes the localizer plugin.
     *
     * Declares and reads the initial pose and topic parameters, creates the
     * drone odometry subscription, the external vision subscription and
     * publisher, the trajectory and odometry publishers and the TF broadcaster,
     * and stores the initial pose.
     */
    void on_initialize() override;

    /**
     * @brief Updates the robot pose in the real-time loop.
     *
     * On the first call, publishes the initial map -> odom transform. Afterwards,
     * stores the latest odometry in the navigation state as "robot_pose".
     *
     * @param nav_state Shared navigation state where the robot pose is stored.
     */
    void update_rt(NavState & nav_state) override;

    /**
     * @brief Updates the robot pose in the non real-time loop.
     *
     * Same as update_rt(), and also publishes the odom -> base frame and
     * map -> odom transforms and appends the current pose to the published
     * trajectory.
     *
     * @param nav_state Shared navigation state where the robot pose is stored.
     */
    void update(NavState & nav_state) override;

    /**
     * @brief Returns the latest robot pose received from the odometry.
     * @return Transform built from the position and orientation of the last odometry message.
     */
    tf2::Transform get_pose(void);

    protected:

    /**
     * @brief Publishes the map -> odom transform to TF and to the EasyNav TF buffer.
     * @param map2odom Transform from the map frame to the odom frame.
     */
    void publish_odom_TF(const tf2::Transform & map2odom);

    /**
     * @brief Publishes the odom -> robot base frame transform to TF and to the EasyNav TF buffer.
     * @param map2bf Transform from the odom frame to the robot base frame.
     */
    void publish_bf_TF(const tf2::Transform & map2bf);

    /**
     * @brief Publishes the initial map -> odom transform from init_pose_ and
     *        marks the odometry as initialized.
     */
    void init_odom(void);

    /**
     * @brief Prints the translation and rotation (quaternion) of a transform to stderr.
     * @param tf Transform to print.
     */
    void printTransform(const tf2::Transform & tf);

    /**
     * @brief Sets the initial pose of the robot.
     * @param x Initial X position (m).
     * @param y Initial Y position (m).
     * @param z Initial Z position (m).
     * @param yaw Initial yaw angle (rad).
     */
    void set_init_pose(double x, double y, double z, double yaw);

    /**
     * @brief Builds an odometry message from the latest robot pose.
     *
     * The message is expressed in the odom frame with the robot base frame as
     * child, and keeps the twist of the drone odometry. Also updates odom_tf_.
     *
     * @return Odometry message with the current robot pose.
     */
    nav_msgs::msg::Odometry get_odom(void);

    /// Subscription to the drone odometry, used as robot pose.
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

    /// Topic of the drone odometry (autopilot estimate) used as robot pose.
    std::string odom_topic_{"/mavros/mavros/local_position/odom"};

    /// Subscription to the odometry sent to the autopilot as external vision.
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr vision_source_sub_;

    /// Topic of the odometry sent to the autopilot as external vision (LiDAR odometry).
    std::string vision_source_topic_{"/genz/odometry"};

    /// Trajectory followed by the robot, as the list of poses received so far.
    nav_msgs::msg::Path trajectory_;

    /// Publisher of the robot trajectory (trajectory_).
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

    /// Publisher that republishes the received drone odometry.
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

    /**
     * @brief Sends an odometry message to the autopilot as external vision.
     *
     * Publishes its pose as a PoseStamped in the map frame (ENU), with the same stamp.
     * Poses with non-finite values are dropped, so that an odometry failure never
     * reaches the autopilot estimator.
     *
     * @param odom Odometry message to send.
     */
    void publish_vision_pose(const nav_msgs::msg::Odometry & odom);

    /// Publisher of the odometry pose as external vision for the autopilot (MAVROS vision_pose).
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr vision_pose_pub_;

    /// Topic where the external vision pose is published. Empty disables it.
    std::string vision_pose_topic_{"/mavros/mavros/vision_pose/pose"};

    /// Maximum speed (m/s) between two poses sent as external vision; faster jumps of the
    /// odometry are not sent. 0 disables the check.
    double vision_max_speed_{1.5};

    /// Distance (m) always allowed between two poses sent as external vision.
    double vision_jump_margin_{0.15};

    /// Time (s) after which a pose is sent again even if the odometry is still far.
    double vision_max_reject_time_{3.0};

    /// Stamp and position of the last pose sent as external vision.
    rclcpp::Time last_vision_stamp_{0, 0, RCL_ROS_TIME};
    geometry_msgs::msg::Point last_vision_position_;
    bool has_last_vision_{false};

    /// If true, the odometry sent as external vision is aligned with gravity. The odometry
    /// starts with the attitude that the robot has on the ground, so without this its frame
    /// is tilted and a level flight looks like a climb or a descent.
    bool vision_gravity_align_{true};

    /// Distance (m) from the start of the odometry up to which the alignment is refined.
    double vision_align_distance_{0.1};

    /// Roll and pitch (rad) of the odometry frame with respect to gravity.
    double align_roll_{0.0}, align_pitch_{0.0};

    /// Samples used for the alignment, and whether it is final.
    int align_samples_{0};
    bool align_frozen_{false};

    /// True once the drone odometry (attitude from the autopilot) has been received.
    bool has_odom_{false};

    /// Last drone odometry message received.
    nav_msgs::msg::Odometry odom_msg_;

    /// Initial pose of the robot, read from the plugin parameters.
    geometry_msgs::msg::Pose init_pose_;

    /// Latest robot pose as a transform, updated in get_odom().
    tf2::Transform odom_tf_{tf2::Transform::getIdentity()};

    /// Timestamp of the last drone odometry message, used to stamp the published transforms.
    rclcpp::Time last_input_time_;

    /// Broadcaster used to publish transforms to TF.
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    /// True once the initial map -> odom transform has been published.
    bool initialized_odom_{false};

};

} // namespace easynav

#endif // DRAINY__LOCALIZER__DRAINYLOCALIZER_HPP_
