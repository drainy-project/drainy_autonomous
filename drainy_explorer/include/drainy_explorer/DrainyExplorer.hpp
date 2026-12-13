// Copyright 2026 Intelligent Robotics Lab

/// \file
/// \brief Declaration of the DrainyExplorer node.

#include <utility>
#include <vector>
#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/macros.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/goals.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.hpp"

#include "easynav_system/GoalManagerClient.hpp"

#include "drainy_common/DrainyMap.hpp"

using namespace std::chrono_literals;

namespace easynav
{

/**
 * @brief Builds a quaternion message from a yaw angle.
 * @param angle Rotation around the Z axis, in radians.
 * @return Quaternion with zero roll and pitch and the given yaw.
 */
inline geometry_msgs::msg::Quaternion setYaw(double angle)
{
  tf2::Quaternion q;
  q.setRPY(0, 0, angle);
  return tf2::toMsg(q);
}

/**
 * @brief ROS 2 node that autonomously explores the environment.
 *
 * Receives the occupancy map and the robot pose, looks for free cells along the
 * forward, left, right and backward directions of the robot, and sends them as
 * navigation goals through the EasyNav GoalManager. The exploration is driven
 * by a state machine executed periodically by a timer.
 */
class DrainyExplorer : public rclcpp::Node
{
    public:
    RCLCPP_SMART_PTR_DEFINITIONS(DrainyExplorer)

    /**
     * @brief Constructor.
     *
     * Creates the cycle timer and the subscriptions to the map and to the
     * navigation control topics.
     *
     * @param options Node options.
     */
    explicit DrainyExplorer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

    /**
     * @brief Default destructor.
     */
    ~DrainyExplorer() = default;

    private:
    /**
     * @brief States of the exploration state machine.
     */
    enum class ExplorerState {
      IDLE,           ///< Waiting to start; initializes the node and looks for the first goal.
      EXPLORING,      ///< A goal has been sent and the robot is navigating towards it.
      FINISHED,       ///< No more goals were found; the exploration is completed.
      ERROR,          ///< Navigation failed, was rejected or was cancelled.
      DO_AT_WAYPOINT  ///< A goal has been reached; looks for the next one.
    };

    /**
     * @brief Search direction used to look for free cells around the robot.
     */
    struct SearchDirection {
      /// Step forward of the robot, in cells.
      int dx;
      /// Step to the left of the robot, in cells.
      int dy;
      /// Yaw offset (rad) added to the heading of the robot for the goal orientation.
      double yaw_offset;
      /// Human-readable name of the direction, used for logging.
      std::string name;
    };

    /**
     * @brief Initializes the exploration: sets the frame of the goals message
     *        and stores the current pose as the home position.
     */
    void initialize();

    /**
     * @brief Executes one iteration of the exploration state machine.
     *
     * Called periodically by timer_.
     */
    void cycle();

    /**
     * @brief Looks for a new goal and sends it to the GoalManager.
     *
     * Directions are checked in order: forward, left, right and backward. The
     * first free cell found is sent as a goal.
     *
     * @return true if a goal was found and sent, false otherwise.
     */
    bool find_goal();

    /**
     * @brief Stores the current robot pose as the home position.
     */
    void set_home();

    /**
     * @brief Searches for a free cell along a given direction from the robot position.
     *
     * The directions are relative to the heading of the corridor where the robot is
     * (corridor_heading()). The free cells are counted in
     * a straight line from the robot, up to max_long_ meters and until the first cell that is
     * not free; the goal is placed goal_margin_ before that point and at most step_long_ away.
     *
     * @param direction Direction in which to search.
     * @param goal Output vector filled with the goal as {x, y, yaw, free distance seen,
     *        x and y of the end of the free space seen}.
     * @return true if a free cell was found, false otherwise.
     */
    bool search_goal_in_direction(const SearchDirection& direction, std::vector<double>& goal);

    /**
     * @brief Opening seen by the robot that it has not explored yet.
     */
    struct Opening {
      /// Goal that enters the opening (x, y, yaw).
      double x, y, yaw;
      /// End of the free space seen through the opening.
      double end_x, end_y;
      /// Point of the trail from which the opening was seen.
      size_t trail;
      /// Name of the direction, used for logging.
      std::string name;
    };

    /**
     * @brief Value of the map at a point: 0 free, 100 occupied, anything else unknown.
     */
    uint8_t value_at(double wx, double wy) const;

    /**
     * @brief Number of free cells in a straight line from the robot along a direction.
     *
     * An unknown cell with free cells on both sides counts as free. The count stops at the
     * first cell that is not free or that has an occupied cell beside it.
     *
     * @param ux X component of the direction (unit vector, map frame).
     * @param uy Y component of the direction.
     * @param open_end If given, set to true when the count stops at unknown cells and to
     *        false when it stops at an obstacle or at max_long_.
     */
    int free_reach(double ux, double uy, bool * open_end = nullptr) const;

    /**
     * @brief Heading of the corridor where the robot is.
     *
     * The direction, within heading_fan_ of the heading of the robot, in which the free
     * space reaches farthest. The search directions are relative to it, so the corridors
     * do not need to follow the axes of the map.
     */
    double corridor_heading() const;

    /**
     * @brief Checks that there is no occupied cell closer than goal_clearance_ to a point.
     */
    bool is_clear(double wx, double wy) const;

    /**
     * @brief Position in visited_ of the last visit near a point, or -1 if the robot has not
     *        been there.
     */
    int last_visit(double x, double y) const;

    /**
     * @brief Checks whether a goal leads to a place where the robot has not been.
     *
     * Forward and backward goals are new if the goal itself has not been visited. A forward
     * goal is also new if the free space ahead ends at unknown cells in a place where the robot
     * has not been (the map does not show yet how the corridor goes on). A side goal
     * is new if the end of the free space seen through it has not been visited nor tried and
     * that space is deep enough to take the robot out of what it has already covered:
     * visited_radius_ + goal_margin_ + min_long_.
     */
    bool is_new(const SearchDirection& direction, const std::vector<double>& goal) const;

    /**
     * @brief Stores an opening to come back to it later, unless it is already stored.
     */
    void remember_opening(const SearchDirection& direction, const std::vector<double>& goal);

    /**
     * @brief Looks for side openings from the current pose and stores the new ones.
     *
     * Called while the robot navigates, so that the openings between two goals are not missed.
     */
    void look_for_openings();

    /**
     * @brief Next goal of the way back to the nearest stored opening, along the trail.
     *
     * @param goal Output vector filled with the goal as {x, y, yaw}.
     * @param name Output name of the goal, used for logging.
     * @return true if there is a stored opening to go to.
     */
    bool return_goal(std::vector<double>& goal, std::string& name);

    /**
     * @brief Looks for a junction in the free space ahead, beyond where the forward goals reach.
     *
     * The forward goals stay goal_margin_ before the end of the free space, so the robot never
     * stands in a junction that is at the end of a corridor. This looks for free space to the
     * sides of the line ahead that is deeper than at the position of the robot by min_long_
     * and where a goal fits (goal_margin_ + min_long_), and places the goal on the line,
     * facing that side. Nothing depends on the size of the corridors.
     *
     * @param goal Output vector filled with the goal as {x, y, yaw}.
     * @param name Output name of the goal, used for logging.
     * @return true if there is a junction ahead that has not been tried.
     */
    bool junction_goal(std::vector<double>& goal, std::string& name);

    /**
     * @brief Sends a goal to the GoalManager.
     */
    void send_goal(const std::vector<double>& goal, const std::string& name);

    /// Current state of the exploration state machine.
    ExplorerState state_ {ExplorerState::IDLE};

    /// True once the GoalManager client has been created and the node initialized.
    bool initialized_ {false};

    /// True once the exploration has finished, to avoid restarting it.
    bool completed_ {false};

    /// True once EasyNav's /easynav_control publisher has been discovered for long enough.
    bool easynav_ready_ {false};

    /// True while EasyNav's publisher is visible; easynav_seen_time_ is when it appeared.
    bool easynav_seen_ {false};
    std::chrono::steady_clock::time_point easynav_seen_time_;

    /// Number of cycles spent waiting for the goal to be accepted.
    size_t send_retries_ {0};

    /// Maximum number of cycles to wait for the goal to be accepted before resending it.
    const size_t max_retries_ {3};

    /// Type of the last navigation control message received from the GoalManager.
    uint last_control_type_ {0};

    /// Distance (m) from the robot up to which free space is looked for in each direction.
    double max_long_{8.0};

    /// Maximum distance (m) from the robot to a goal.
    double step_long_{3.0};

    /// Distance (m) kept between the goal and the end of the free space seen in its direction.
    double goal_margin_{2.0};

    /// Distance (m) on each side within which an unknown cell needs a free cell to count as free.
    double side_long_{2.0};

    /// Shortest distance (m) to a goal.
    double min_long_{1.0};

    /// Distance (m) around the places where the robot has been that counts as visited.
    double visited_radius_{2.0};

    /// Time (s) without moving after which the goal is abandoned.
    double stuck_time_{20.0};

    /// @brief Distance around a goal that has to be free of occupied cells [m].
    double goal_clearance_{1.0};

    /// Places where the robot has been (x, y), in the order in which it visited them.
    std::vector<std::pair<double, double>> visited_;

    /// Positions flown by the robot (x, y), one every meter: the way back to the openings.
    std::vector<std::pair<double, double>> trail_;

    /// Openings seen and not explored yet.
    std::vector<Opening> pending_;

    /// Ends of the side openings already tried.
    std::vector<std::pair<double, double>> probed_;

    /// End of the opening that the robot is going back to (valid while returning_ is true).
    double return_end_x_{0.0}, return_end_y_{0.0};

    /// True while the current goal is part of the way back to an opening.
    bool returning_{false};

    /// Goals of the way back abandoned in a row, and how many are accepted before forgetting
    /// the opening. After one, the next goal is the nearest point of the trail.
    size_t return_failures_{0};
    const size_t max_return_failures_{3};

    /**
     * @brief Called when a goal is abandoned: on the way back to an opening, tries again
     *        from the trail and, after max_return_failures_ times, forgets the opening.
     *        Any other goal is written down in abandoned_.
     */
    void goal_abandoned();

    /// Place of a goal that the robot could not reach, and how many times it failed.
    struct Abandoned
    {
      double x;
      double y;
      int count;
    };

    /// Goals abandoned while exploring. The first failure may be a passing problem, so the
    /// goal can be chosen once more; after max_abandons_ failures the place is given up.
    std::vector<Abandoned> abandoned_;
    const int max_abandons_{2};

    /// Checks whether the goals at that place have been given up.
    bool given_up(double x, double y) const;

    /// New goals sent since the abandoned goals were last tried again, and whether they
    /// have been tried again at all.
    size_t new_goals_{0};
    bool retried_{false};

    /// Time (s) at a waypoint without a new place to go before going back or revisiting.
    double settle_time_{1.0};

    /// Half width (rad) and step (rad) of the fan of directions, around the heading of the
    /// robot, among which the heading of the corridor is looked for.
    double heading_fan_{0.70};
    double heading_step_{0.0873};

    /// Longest step (m) of the way back to an opening.
    double return_step_{6.0};

    /// Goals in a row to places already visited, and how many are accepted before finishing.
    size_t revisits_{0};
    size_t max_revisits_{10};

    /// When the robot reached the last waypoint.
    std::chrono::steady_clock::time_point waypoint_time_;

    /// Cycles since the side openings were last looked for while navigating.
    size_t opening_cycles_{0};

    /// Position of the robot when it last moved, and when that was.
    double progress_x_{0.0}, progress_y_{0.0};
    std::chrono::steady_clock::time_point progress_time_;

    /// Cycles in a row without finding a goal at a waypoint.
    size_t no_goal_cycles_{0};

    /// Navigation failures in a row, and how many are accepted before giving up.
    size_t failures_{0};
    const size_t max_failures_{5};

    /// Subscription to the robot pose published by the localizer.
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pose_sub_;

    /// Occupancy map used to look for free cells.
    DrainyMap drainy_map_;

    /// Subscription to the occupancy map published by the maps manager.
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr incoming_map_sub_;

    /// Subscription to the navigation control topic, used to get the current robot pose.
    rclcpp::Subscription<easynav_interfaces::msg::NavigationControl>::SharedPtr incoming_control_sub_;

    /// Frame in which goals and the home position are expressed.
    std::string frame_id_{"map"};

    /// List of goals sent to the GoalManager.
    nav_msgs::msg::Goals goals_;

    /// Goal currently being navigated to.
    geometry_msgs::msg::PoseStamped current_goal_;

    /// Home position, set to the robot pose when the exploration starts.
    geometry_msgs::msg::PoseStamped current_home_;

    /// Latest known robot pose.
    geometry_msgs::msg::PoseStamped current_pose_;

    /// Client used to send goals to the EasyNav GoalManager and monitor their state.
    GoalManagerClient::SharedPtr gm_client_;

    /// Time at which the robot reached the last waypoint.
    rclcpp::Time pause_start_time_;

    /// Time to wait at each waypoint before looking for the next goal. Currently unused.
    rclcpp::Duration pause_duration_ = rclcpp::Duration::from_seconds(2.0);

    /// Timer that periodically calls cycle().
    rclcpp::TimerBase::SharedPtr timer_;

};

} // namespace easynav
