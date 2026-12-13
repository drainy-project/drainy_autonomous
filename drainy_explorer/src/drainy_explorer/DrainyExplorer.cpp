// Copyright 2026 Intelligent Robotics Lab

#include "drainy_explorer/DrainyExplorer.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace easynav
{
  DrainyExplorer::DrainyExplorer(const rclcpp::NodeOptions & options)
  : Node("explorer_node", options)
  {
    timer_ = this->create_wall_timer(
          100ms,
          std::bind(&DrainyExplorer::cycle, this));

    incoming_map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
          "/maps_manager_node/drainy/map",
          rclcpp::QoS(100),
          [&](nav_msgs::msg::OccupancyGrid::ConstSharedPtr raw_msg) {
            drainy_map_.from_occupancy_grid(*raw_msg);
            }
          );
           
    incoming_control_sub_ = create_subscription<easynav_interfaces::msg::NavigationControl>(
        "/easynav_control",
        rclcpp::QoS(100),
        [&](easynav_interfaces::msg::NavigationControl raw_msg) {
          // Only the feedback of EasyNav carries the robot pose (the requests sent from this
          // node arrive here too, with an empty pose)
          if (raw_msg.type == easynav_interfaces::msg::NavigationControl::FEEDBACK) {
            current_pose_.pose = raw_msg.current_pose.pose;
          }
          }
        );    

    // Robot pose also while EasyNav is not navigating
    pose_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/localizer_node/drainy/odometry",
        rclcpp::SensorDataQoS(),
        [&](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          current_pose_.pose = msg->pose.pose;
          }
        );

    max_long_ = declare_parameter("max_long", max_long_);
    step_long_ = declare_parameter("step_long", step_long_);
    goal_margin_ = declare_parameter("goal_margin", goal_margin_);
    min_long_ = declare_parameter("min_long", min_long_);
    visited_radius_ = declare_parameter("visited_radius", visited_radius_);
    stuck_time_ = declare_parameter("stuck_time", stuck_time_);
    goal_clearance_ = declare_parameter("goal_clearance", goal_clearance_);
    settle_time_ = declare_parameter("settle_time", settle_time_);
    return_step_ = declare_parameter("return_step", return_step_);
    max_revisits_ = declare_parameter("max_revisits", static_cast<int>(max_revisits_));

  }

  void
  DrainyExplorer::set_home()
  {
    current_home_.header.frame_id = frame_id_;
    current_home_.pose.position.x = current_pose_.pose.position.x;
    current_home_.pose.position.y = current_pose_.pose.position.y;
    current_home_.pose.orientation = current_pose_.pose.orientation;
    RCLCPP_INFO(get_logger(), "Home position was defined at X:= %lf Y:= %lf", 
          current_home_.pose.position.x,
          current_home_.pose.position.y);
  }

  uint8_t
  DrainyExplorer::value_at(double wx, double wy) const
  {
    const int width = static_cast<int>(drainy_map_.width());
    const int height = static_cast<int>(drainy_map_.height());
    auto [x, y] = drainy_map_.world_metric_to_cell(wx, wy);
    return (x < 0 || y < 0 || x >= width || y >= height) ?
           uint8_t(255) : drainy_map_.get_data(y * width + x);
  }

  int
  DrainyExplorer::free_reach(double ux, double uy, bool * open_end) const
  {
    const double res = drainy_map_.resolution();
    const double x0 = current_pose_.pose.position.x;
    const double y0 = current_pose_.pose.position.y;
    // Unit vector to the left of the direction
    const double lx = -uy;
    const double ly = ux;

    // The map only marks as free the cells between the robot and the walls that it sees, so
    // the cells straight ahead in a corridor stay unknown between the free cells of both
    // sides. Such a cell counts as free; an unknown cell with nothing known beside it does not.
    const int side_cells = static_cast<int>(side_long_ / res);
    auto free_beside = [&](double wx, double wy, double sx, double sy) {
        for (int k = 1; k <= side_cells; ++k) {
          const uint8_t v = value_at(wx + sx * k * res, wy + sy * k * res);
          if (v == 0) {return true;}
          if (v == 100) {return false;}
        }
        return false;
      };

    // Free cells in a straight line from the robot, with no obstacle beside them. The search
    // stops at the first cell that is not free: what is behind a wall cannot be reached.
    int reach = 0;
    if (open_end != nullptr) {*open_end = false;}
    for(int i = 1; i <= static_cast<int>(max_long_ / res); ++i)
    {
      const double wx = x0 + ux * i * res;
      const double wy = y0 + uy * i * res;
      const uint8_t v = value_at(wx, wy);
      if (v == 100) {break;}
      if (v != 0 && !(free_beside(wx, wy, lx, ly) && free_beside(wx, wy, -lx, -ly))) {
        // The free space ends where the map knows nothing yet, not at a wall
        if (open_end != nullptr) {*open_end = true;}
        break;
      }
      if (value_at(wx + lx * res, wy + ly * res) == 100 ||
        value_at(wx - lx * res, wy - ly * res) == 100)
      {
        break;
      }
      reach = i;
    }
    return reach;
  }

  double
  DrainyExplorer::corridor_heading() const
  {
    // Free distance along each direction of a fan around the heading of the robot. The
    // corridor goes where that distance is longest.
    const double yaw = tf2::getYaw(current_pose_.pose.orientation);
    const double res = drainy_map_.resolution();
    const int half = static_cast<int>(std::lround(heading_fan_ / heading_step_));
    std::vector<int> reach(2 * half + 1, 0);
    int longest = 0;
    for (int k = -half; k <= half; ++k) {
      const double angle = yaw + k * heading_step_;
      reach[k + half] = free_reach(std::cos(angle), std::sin(angle));
      longest = std::max(longest, reach[k + half]);
    }
    // Directions as long as the longest one, but for 1 m, and the run of them that is
    // closest to the heading of the robot
    const int enough = longest - static_cast<int>(1.0 / res);
    int best_first = 0;
    int best_last = -1;
    int best_off = 2 * half + 2;
    for (int first = 0; first <= 2 * half; ++first) {
      if (reach[first] < enough) {continue;}
      int last = first;
      while (last + 1 <= 2 * half && reach[last + 1] >= enough) {++last;}
      const int off = (first <= half && half <= last) ? 0 :
        std::min(std::abs(first - half), std::abs(last - half));
      if (off < best_off) {
        best_off = off;
        best_first = first;
        best_last = last;
      }
      first = last;
    }
    if (best_last < best_first) {return yaw;}
    // The direction of that run closest to the heading of the robot, away from its edges
    // (the walls): in a corridor it is its axis, and in an open place the heading itself.
    const int inset = std::min(2, (best_last - best_first) / 2);
    const int chosen = std::clamp(half, best_first + inset, best_last - inset);
    return yaw + (chosen - half) * heading_step_;
  }

  bool
  DrainyExplorer::search_goal_in_direction(const SearchDirection& direction, std::vector<double>& goal)
  {
    const double res = drainy_map_.resolution();
    const double x0 = current_pose_.pose.position.x;
    const double y0 = current_pose_.pose.position.y;

    // The directions are relative to the corridor where the robot is, whatever its
    // orientation in the map: after a turn, forward is the new corridor.
    const double heading = corridor_heading();
    const double ux = direction.dx * std::cos(heading) - direction.dy * std::sin(heading);
    const double uy = direction.dx * std::sin(heading) + direction.dy * std::cos(heading);
    // Unit vector to the left of the direction
    const double lx = -uy;
    const double ly = ux;

    // Free space in a straight line from the robot (free_reach())
    const int side_cells = static_cast<int>(side_long_ / res);
    bool open_end = false;
    const int reach = free_reach(ux, uy, &open_end);

    // The goal stays goal_margin_ before the end of the free space and at most step_long_
    // from the robot: with short steps the robot decides again inside every junction.
    int goal_cells = std::min(
      reach - static_cast<int>(goal_margin_ / res),
      static_cast<int>(step_long_ / res));
    const int min_cells = static_cast<int>(min_long_ / res);
    goal.resize(7);
    goal[3] = reach * res;
    // 1 if the free space ends at unknown cells (there may be more behind), 0 at a wall
    goal[6] = open_end ? 1.0 : 0.0;
    // End of the free space seen in this direction
    goal[4] = x0 + ux * goal[3];
    goal[5] = y0 + uy * goal[3];

    // A goal next to an obstacle cannot be reached without touching it: the goal needs
    // goal_clearance_ around it without occupied cells.
    auto clear = [&](double wx, double wy) {return is_clear(wx, wy);};

    // Distance, in cells, to the wall on one side of the goal (0 if there is none)
    auto wall_beside = [&](int cells, double sx, double sy) {
        const double gx = x0 + ux * cells * res;
        const double gy = y0 + uy * cells * res;
        for (int k = 1; k <= 2 * side_cells; ++k) {
          if (value_at(gx + sx * k * res, gy + sy * k * res) == 100) {return k;}
        }
        return 0;
      };

    // The farthest goal with clearance. If there is a wall on each side, the goal goes to the
    // middle between them: it is where the controller keeps the robot, and the robot does not
    // zigzag between both. If that point has no clearance (a pillar in the middle of a wide
    // gallery), the goal stays in a straight line from the robot, not at the corner of the cell.
    bool found = false;
    for (; goal_cells >= min_cells && !found; --goal_cells) {
      const double line_x = x0 + ux * goal_cells * res;
      const double line_y = y0 + uy * goal_cells * res;
      const int wall_left = wall_beside(goal_cells, lx, ly);
      const int wall_right = wall_beside(goal_cells, -lx, -ly);
      if (wall_left > 0 && wall_right > 0) {
        const double to_left = (wall_left - wall_right) / 2.0 * res;
        const double mid_x = line_x + lx * to_left;
        const double mid_y = line_y + ly * to_left;
        if (clear(mid_x, mid_y)) {
          goal[0] = mid_x;
          goal[1] = mid_y;
          found = true;
          continue;
        }
      }
      if (clear(line_x, line_y)) {
        goal[0] = line_x;
        goal[1] = line_y;
        found = true;
      }
    }
    if (!found) {
      return false;
    }
    goal[2] = heading + direction.yaw_offset;
    return true;
  }

  bool
  DrainyExplorer::is_clear(double wx, double wy) const
  {
    const int width = static_cast<int>(drainy_map_.width());
    const int height = static_cast<int>(drainy_map_.height());
    const double clear_cells = goal_clearance_ / drainy_map_.resolution();
    auto [cx, cy] = drainy_map_.world_metric_to_cell(wx, wy);
    const int r = static_cast<int>(std::ceil(clear_cells));
    for (int dy = -r; dy <= r; ++dy) {
      for (int dx = -r; dx <= r; ++dx) {
        const int x = cx + dx;
        const int y = cy + dy;
        if (std::hypot(dx, dy) > clear_cells || x < 0 || y < 0 || x >= width || y >= height) {
          continue;
        }
        if (drainy_map_.get_data(y * width + x) == 100) {return false;}
      }
    }
    return true;
  }

  int
  DrainyExplorer::last_visit(double x, double y) const
  {
    int last = -1;
    for (size_t i = 0; i < visited_.size(); ++i) {
      if (std::hypot(visited_[i].first - x, visited_[i].second - y) < visited_radius_) {
        last = static_cast<int>(i);
      }
    }
    return last;
  }

  bool
  DrainyExplorer::given_up(double x, double y) const
  {
    for (const auto & place : abandoned_) {
      if (place.count >= max_abandons_ && std::hypot(place.x - x, place.y - y) < visited_radius_) {
        return true;
      }
    }
    return false;
  }

  bool
  DrainyExplorer::is_new(const SearchDirection& direction, const std::vector<double>& goal) const
  {
    if (given_up(goal[0], goal[1])) {return false;}
    if (direction.dy == 0) {
      if (last_visit(goal[0], goal[1]) < 0) {return true;}
      // Ahead, the map may not show yet how the corridor goes on: a short step towards free
      // space that ends at unknown cells, in a place where the robot has not been, is new too
      return direction.dx > 0 && goal[6] > 0.5 && last_visit(goal[4], goal[5]) < 0;
    }
    // A side goal is always close to where the robot is: what counts is where it leads to,
    // and that a goal inside it would be beyond what the robot has already covered
    if (goal[3] < visited_radius_ + goal_margin_ + min_long_ ||
      last_visit(goal[4], goal[5]) >= 0)
    {
      return false;
    }
    for (const auto & end : probed_) {
      if (std::hypot(end.first - goal[4], end.second - goal[5]) < visited_radius_) {return false;}
    }
    // Once the robot has turned to that side, its next goal is a step forward: it has to be
    // a new place too, or the turn leads nowhere
    const double x0 = current_pose_.pose.position.x;
    const double y0 = current_pose_.pose.position.y;
    const double step = std::min(goal[3] - goal_margin_, step_long_) / goal[3];
    return last_visit(x0 + (goal[4] - x0) * step, y0 + (goal[5] - y0) * step) < 0;
  }

  void
  DrainyExplorer::remember_opening(const SearchDirection& direction, const std::vector<double>& goal)
  {
    // Where the opening leads to: the goal itself, or the end of the free space seen through
    // it for the sides and for a goal ahead that is still on visited ground
    const bool at_goal = direction.dy == 0 && last_visit(goal[0], goal[1]) < 0;
    const double end_x = at_goal ? goal[0] : goal[4];
    const double end_y = at_goal ? goal[1] : goal[5];
    for (const auto & opening : pending_) {
      if (std::hypot(opening.end_x - end_x, opening.end_y - end_y) < visited_radius_) {return;}
    }
    if (trail_.empty()) {return;}
    size_t nearest = 0;
    double nearest_dist = std::numeric_limits<double>::max();
    for (size_t i = 0; i < trail_.size(); ++i) {
      const double dist = std::hypot(
        trail_[i].first - current_pose_.pose.position.x,
        trail_[i].second - current_pose_.pose.position.y);
      if (dist < nearest_dist) {
        nearest_dist = dist;
        nearest = i;
      }
    }
    pending_.push_back({goal[0], goal[1], goal[2], end_x, end_y, nearest, direction.name});
    RCLCPP_INFO(get_logger(), "Opening seen to the %s at X:= %lf Y:= %lf (%zu pending)",
      direction.name.c_str(), end_x, end_y, pending_.size());
  }

  void
  DrainyExplorer::look_for_openings()
  {
    if (drainy_map_.width() < 1) {return;}
    const std::array<SearchDirection, 2> sides = {{
      {0, 1, M_PI / 2.0, "Left"},
      {0, -1, -M_PI / 2.0, "Right"}
    }};
    for (const auto & side : sides) {
      std::vector<double> goal{0.0, 0.0, 0.0, 0.0};
      if (search_goal_in_direction(side, goal) && is_new(side, goal)) {
        remember_opening(side, goal);
      }
    }
  }

  bool
  DrainyExplorer::return_goal(std::vector<double>& goal, std::string& name)
  {
    // Openings that the robot has reached in the meantime are not pending any more
    pending_.erase(
      std::remove_if(pending_.begin(), pending_.end(), [&](const Opening & opening) {
          if (last_visit(opening.end_x, opening.end_y) >= 0) {return true;}
          for (const auto & end : probed_) {
            if (std::hypot(end.first - opening.end_x, end.second - opening.end_y) <
              visited_radius_)
            {
              return true;
            }
          }
          return false;
      }), pending_.end());

    const double x = current_pose_.pose.position.x;
    const double y = current_pose_.pose.position.y;
    const size_t n = trail_.size();
    while (!pending_.empty() && n > 0) {
      // Shortest way over the trail from the robot to every point of it. Two points of the
      // trail are joined if the robot flew from one to the other or if they are side by side.
      size_t start = 0;
      for (size_t i = 1; i < n; ++i) {
        if (std::hypot(trail_[i].first - x, trail_[i].second - y) <
          std::hypot(trail_[start].first - x, trail_[start].second - y))
        {
          start = i;
        }
      }
      const double inf = std::numeric_limits<double>::max();
      std::vector<double> dist(n, inf);
      std::vector<int> previous(n, -1);
      std::vector<bool> done(n, false);
      dist[start] = 0.0;
      for (size_t k = 0; k < n; ++k) {
        size_t u = n;
        for (size_t i = 0; i < n; ++i) {
          if (!done[i] && dist[i] < inf && (u == n || dist[i] < dist[u])) {u = i;}
        }
        if (u == n) {break;}
        done[u] = true;
        for (size_t v = 0; v < n; ++v) {
          if (done[v]) {continue;}
          const double d = std::hypot(
            trail_[u].first - trail_[v].first, trail_[u].second - trail_[v].second);
          const bool consecutive = (u > v ? u - v : v - u) == 1;
          if ((consecutive && d < 2.5) || d < 1.5) {
            if (dist[u] + d < dist[v]) {
              dist[v] = dist[u] + d;
              previous[v] = static_cast<int>(u);
            }
          }
        }
      }

      // The nearest opening
      size_t best = pending_.size();
      for (size_t i = 0; i < pending_.size(); ++i) {
        const size_t node = std::min(pending_[i].trail, n - 1);
        if (dist[node] < inf &&
          (best == pending_.size() || dist[node] < dist[std::min(pending_[best].trail, n - 1)]))
        {
          best = i;
        }
      }
      if (best == pending_.size()) {
        pending_.clear();
        break;
      }
      const Opening opening = pending_[best];
      const size_t target = std::min(opening.trail, n - 1);

      if (dist[target] < 1.5) {
        // The robot is where it saw the opening: the goal is the opening itself
        pending_.erase(pending_.begin() + best);
        probed_.push_back({opening.end_x, opening.end_y});
        if (!is_clear(opening.x, opening.y)) {continue;}
        goal = {opening.x, opening.y, opening.yaw};
        name = opening.name;
        returning_ = false;
        return true;
      }

      // Way back, from the robot to the opening
      std::vector<size_t> way;
      for (int node = static_cast<int>(target); node >= 0; node = previous[node]) {
        way.push_back(static_cast<size_t>(node));
      }
      std::reverse(way.begin(), way.end());

      // The farthest point of the way that is closer than return_step_ and in a straight
      // line from the robot: the corners of the way are waypoints. Only points with
      // goal_clearance_ around them: the robot flew by all of them, but it cannot stop next
      // to an obstacle. If no point within that step has clearance, the first one beyond it.
      // After an abandoned goal the step is the shortest one: the robot goes back onto the
      // trail, away from what stopped it.
      const bool short_step = return_failures_ > 0;
      const size_t none = way.size();
      size_t chosen = none;
      double length = 0.0;
      for (size_t k = 0; k < way.size(); ++k) {
        if (k > 0) {
          length += std::hypot(
            trail_[way[k]].first - trail_[way[k - 1]].first,
            trail_[way[k]].second - trail_[way[k - 1]].second);
        }
        const double seg_x = trail_[way[k]].first - x;
        const double seg_y = trail_[way[k]].second - y;
        const double seg = std::hypot(seg_x, seg_y);
        // Too close to the robot to be a step
        if (seg < 0.6) {continue;}
        bool straight = true;
        for (size_t m = 1; m < k && straight; ++m) {
          const double off = std::abs(
            seg_x * (trail_[way[m]].second - y) - seg_y * (trail_[way[m]].first - x)) / seg;
          straight = off < 0.6;
        }
        if (chosen != none && (short_step || length > return_step_ || !straight)) {break;}
        if (is_clear(trail_[way[k]].first, trail_[way[k]].second)) {chosen = k;}
      }
      if (chosen == none) {
        // No point of the way can be a goal: that opening cannot be reached
        probed_.push_back({opening.end_x, opening.end_y});
        pending_.erase(pending_.begin() + best);
        continue;
      }
      const double goal_x = trail_[way[chosen]].first;
      const double goal_y = trail_[way[chosen]].second;
      // Heading of the way back: the direction of the step, or the current heading if the
      // step is too short to give one
      const double heading = std::hypot(goal_x - x, goal_y - y) > 1.0 ?
        std::atan2(goal_y - y, goal_x - x) : tf2::getYaw(current_pose_.pose.orientation);
      goal = {goal_x, goal_y, heading};
      name = "Return";
      returning_ = true;
      return_end_x_ = opening.end_x;
      return_end_y_ = opening.end_y;
      return true;
    }
    return false;
  }

  bool
  DrainyExplorer::junction_goal(std::vector<double>& goal, std::string& name)
  {
    const double res = drainy_map_.resolution();
    const double x0 = current_pose_.pose.position.x;
    const double y0 = current_pose_.pose.position.y;
    const double heading = corridor_heading();
    const double fx = std::cos(heading);
    const double fy = std::sin(heading);
    auto is_free = [&](double wx, double wy) {return value_at(wx, wy) == 0;};

    const int max_cells = static_cast<int>(max_long_ / res);
    const int first = static_cast<int>(std::ceil(min_long_ / res));
    // Free cells to each side of the robot: the width of the corridor where it is
    std::array<int, 2> here = {0, 0};
    for (int s = 0; s < 2; ++s) {
      const int side = s == 0 ? 1 : -1;
      while (here[s] < max_cells && is_free(
          x0 - fy * side * (here[s] + 1) * res, y0 + fx * side * (here[s] + 1) * res))
      {
        ++here[s];
      }
    }

    int best_depth = 0;
    double best_end_x = 0.0;
    double best_end_y = 0.0;
    for (int i = 1; i <= max_cells; ++i) {
      const double wx = x0 + fx * i * res;
      const double wy = y0 + fy * i * res;
      if (!is_free(wx, wy)) {break;}
      if (i < first) {continue;}
      for (int side : {1, -1}) {
        // To the left of the robot (side 1) or to its right (side -1)
        const double sx = -fy * side;
        const double sy = fx * side;
        int depth = 0;
        while (depth < max_cells &&
          is_free(wx + sx * (depth + 1) * res, wy + sy * (depth + 1) * res))
        {
          ++depth;
        }
        // A junction: deeper than the corridor of the robot, and with room for the step
        // forward that the robot will take once it has turned there, which has to lead to a
        // new place (farther than visited_radius_ from the junction itself)
        const double step = std::min(depth * res - goal_margin_, step_long_);
        if (step <= visited_radius_ || depth * res < here[side > 0 ? 0 : 1] * res + min_long_ ||
          depth <= best_depth)
        {
          continue;
        }
        const double end_x = wx + sx * depth * res;
        const double end_y = wy + sy * depth * res;
        if (last_visit(end_x, end_y) >= 0 || last_visit(wx + sx * step, wy + sy * step) >= 0 ||
          !is_clear(wx, wy))
        {
          continue;
        }
        bool tried = false;
        for (const auto & end : probed_) {
          tried = tried || std::hypot(end.first - end_x, end.second - end_y) < visited_radius_;
        }
        if (tried) {continue;}
        best_depth = depth;
        best_end_x = end_x;
        best_end_y = end_y;
        goal = {wx, wy, heading + side * M_PI / 2.0};
        name = side > 0 ? "Left" : "Right";
      }
    }
    if (best_depth == 0) {return false;}
    probed_.push_back({best_end_x, best_end_y});
    RCLCPP_INFO(get_logger(), "Junction ahead, towards X:= %lf Y:= %lf", best_end_x, best_end_y);
    return true;
  }

  void
  DrainyExplorer::goal_abandoned()
  {
    if (!returning_) {
      // Not to choose that goal again, but for once more: what stopped the robot may be gone
      const double x = current_goal_.pose.position.x;
      const double y = current_goal_.pose.position.y;
      bool known = false;
      for (auto & place : abandoned_) {
        if (std::hypot(place.x - x, place.y - y) < visited_radius_) {
          ++place.count;
          known = true;
        }
      }
      if (!known) {abandoned_.push_back({x, y, 1});}
      return;
    }
    if (++return_failures_ >= max_return_failures_) {
      // The way back to that opening does not work: forget it
      RCLCPP_WARN(get_logger(), "Opening at X:= %lf Y:= %lf abandoned", return_end_x_,
        return_end_y_);
      probed_.push_back({return_end_x_, return_end_y_});
      return_failures_ = 0;
      returning_ = false;
    }
  }

  void
  DrainyExplorer::send_goal(const std::vector<double>& goal, const std::string& name)
  {
    RCLCPP_INFO(get_logger(), "%s case", name.c_str());
    geometry_msgs::msg::PoseStamped goal_pose;
    goal_pose.header.frame_id = frame_id_;
    goal_pose.pose.position.x = goal[0];
    goal_pose.pose.position.y = goal[1];
    goal_pose.pose.orientation = setYaw(goal[2]);
    // Send only the new goal: EasyNav navigates the list in order, so keeping the
    // previous (already reached) goals would send the robot back to the first one.
    goals_.goals.clear();
    goals_.goals.push_back(goal_pose);
    gm_client_->send_goals(goals_);
    current_goal_ = goal_pose;
    progress_x_ = current_pose_.pose.position.x;
    progress_y_ = current_pose_.pose.position.y;
    progress_time_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(get_logger(), "Goal sent at X:= %lf Y:= %lf", goal[0], goal[1]);
  }

  bool
  DrainyExplorer::find_goal()
  {
    auto width = drainy_map_.width();
    if (width < 1)
    {
      RCLCPP_INFO(get_logger(), "The map is not available");
      return false;
    }

    std::array<SearchDirection, 4> directions = {{
      {1, 0, 0.0, "Forward"},
      {0, 1, M_PI / 2.0, "Left"},
      {0, -1, -M_PI / 2.0, "Right"},
      {-1, 0, M_PI, "Backward"}
    }};

    // Free distance seen in each direction and goal in it
    std::array<bool, 4> valid = {false, false, false, false};
    std::array<std::vector<double>, 4> goals;
    for (size_t i = 0; i < directions.size(); ++i) {
      goals[i] = {0.0, 0.0, 0.0, 0.0};
      valid[i] = search_goal_in_direction(directions[i], goals[i]);
    }

    // Forward goes first only while the corridor goes on as far as the robot looks. If its end
    // is in sight, a side corridor is better than flying to the end and coming back.
    const bool forward_open = valid[0] && goals[0][3] >= max_long_ - drainy_map_.resolution();
    const std::array<size_t, 4> order = forward_open ?
      std::array<size_t, 4>{0, 1, 2, 3} : std::array<size_t, 4>{1, 2, 0, 3};

    // After a turn the map still has to show what is ahead. Until settle_time_ has passed at
    // the waypoint, the robot only goes on if the corridor ahead is open and new (not on the
    // way back to an opening, which is known ground).
    const bool settled = returning_ || std::chrono::steady_clock::now() - waypoint_time_ >=
      std::chrono::duration<double>(settle_time_);

    // 1. The first direction that leads to a place where the robot has not been. The other
    // new directions are stored, to come back to them.
    for (size_t i : order)
    {
      if (!valid[i] || !is_new(directions[i], goals[i])) {continue;}
      if (!settled && !(i == 0 && forward_open)) {return false;}
      for (size_t j : order) {
        if (j != i && j != 3 && valid[j] && is_new(directions[j], goals[j])) {
          remember_opening(directions[j], goals[j]);
        }
      }
      if (directions[i].dy != 0) {
        probed_.push_back({goals[i][4], goals[i][5]});
      }
      returning_ = false;
      revisits_ = 0;
      ++new_goals_;
      send_goal(goals[i], directions[i].name);
      return true;
    }

    // 2. Nothing new from here: wait for the map before going somewhere else
    if (!settled) {return false;}

    // 3. A junction at the end of the corridor ahead, where the forward goals do not reach
    std::vector<double> junction{0.0, 0.0, 0.0};
    std::string junction_name;
    if (junction_goal(junction, junction_name)) {
      returning_ = false;
      revisits_ = 0;
      ++new_goals_;
      send_goal(junction, junction_name);
      return true;
    }

    // 4. Back to the nearest opening that was seen and not explored
    std::vector<double> back{0.0, 0.0, 0.0};
    std::string back_name;
    if (return_goal(back, back_name)) {
      revisits_ = 0;
      send_goal(back, back_name);
      return true;
    }
    returning_ = false;

    // 5. No opening is pending: the direction that leads to the place visited longest ago,
    // a limited number of times in a row
    bool found = false;
    int best_visit = 0;
    size_t best = 0;
    for (size_t i : order)
    {
      if (!valid[i] || given_up(goals[i][0], goals[i][1])) {continue;}
      const int visit = last_visit(goals[i][0], goals[i][1]);
      if (!found || visit < best_visit) {
        found = true;
        best_visit = visit;
        best = i;
      }
    }
    if (found && revisits_ < max_revisits_)
    {
      ++revisits_;
      send_goal(goals[best], directions[best].name);
      return true;
    }

    // 6. Before the map is given as completed, the goals that the robot abandoned are tried
    // again: once, and once more every time that it has found new places since
    if (!abandoned_.empty() && (!retried_ || new_goals_ > 0)) {
      RCLCPP_INFO(get_logger(), "Nothing else to explore: the abandoned goals are tried again");
      abandoned_.clear();
      retried_ = true;
      new_goals_ = 0;
      revisits_ = 0;
      return false;
    }

    RCLCPP_INFO(get_logger(), "No Goals availables");
    return false;
  }

  void
  DrainyExplorer::initialize()
  {

    goals_.header.frame_id = frame_id_;
    waypoint_time_ = std::chrono::steady_clock::now();

    set_home();

  }

  void
  DrainyExplorer::cycle()
  {
    // Places where the robot has been, one every meter
    if (initialized_ && (visited_.empty() || std::hypot(
        current_pose_.pose.position.x - visited_.back().first,
        current_pose_.pose.position.y - visited_.back().second) > 1.0))
    {
      visited_.push_back({current_pose_.pose.position.x, current_pose_.pose.position.y});
    }
    if (initialized_ && (trail_.empty() || std::hypot(
        current_pose_.pose.position.x - trail_.back().first,
        current_pose_.pose.position.y - trail_.back().second) > 1.0))
    {
      trail_.push_back({current_pose_.pose.position.x, current_pose_.pose.position.y});
    }

    switch (state_) {
      case ExplorerState::IDLE:
        {
          if (!initialized_) {
            RCLCPP_INFO(get_logger(), "Initializing exploring");
            gm_client_ = GoalManagerClient::make_shared(shared_from_this());
            initialize();
            initialized_ = true;
          }

          // TO DO service in IDLE state to decide

          // Do not send the first goal until EasyNav's /easynav_control publisher has been
          // discovered (plus a short margin): otherwise its ACCEPT is lost and the
          // GoalManagerClient later rejects the FEEDBACK messages as unexpected.
          if (!easynav_ready_) {
            const auto now_steady = std::chrono::steady_clock::now();
            if (count_publishers("/easynav_control") < 2) {
              RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                "Waiting for EasyNav on /easynav_control");
              easynav_seen_ = false;
              break;
            }
            if (!easynav_seen_) {
              easynav_seen_ = true;
              easynav_seen_time_ = now_steady;
            }
            if (now_steady - easynav_seen_time_ < std::chrono::seconds(1)) {break;}
            easynav_ready_ = true;
          }

          if (!completed_ && find_goal()){
            RCLCPP_INFO(get_logger(), "Exploration has been activated");
            state_ = ExplorerState::EXPLORING;
          }
          
        }
        break;

      case ExplorerState::EXPLORING:
        {
          auto nav_state = gm_client_->get_state();
          switch (nav_state) {
            case GoalManagerClient::State::SENT_GOAL:
              last_control_type_ = gm_client_->get_last_control().type;

              if (last_control_type_ == easynav_interfaces::msg::NavigationControl::REQUEST) {
                if (send_retries_ < max_retries_) {
                  send_retries_++;
                  RCLCPP_INFO(get_logger(), "Waiting for ACCEPT... attempt %zu/%zu", send_retries_,
                  max_retries_);
                } else {
                  RCLCPP_WARN(get_logger(), "No ACCEPT received after %zu attempts, resending goal",
                  max_retries_);
                  send_retries_ = 0;
                  state_ = ExplorerState::IDLE;
                }
              } else if (last_control_type_ == easynav_interfaces::msg::NavigationControl::ACCEPT) {
                send_retries_ = 0;
              }
              break;

            case GoalManagerClient::State::NAVIGATION_REJECTED:
            case GoalManagerClient::State::NAVIGATION_FAILED:
            case GoalManagerClient::State::NAVIGATION_CANCELLED:
            case GoalManagerClient::State::ERROR:
              if (++failures_ > max_failures_) {
                RCLCPP_ERROR(get_logger(), "Navigation finished with error %s",
                        gm_client_->get_result().status_message.c_str());
                state_ = ExplorerState::ERROR;
              } else {
                // That goal cannot be reached: count it as visited and look for another one
                RCLCPP_WARN(get_logger(), "Navigation failed (%s): looking for another goal",
                        gm_client_->get_result().status_message.c_str());
                goal_abandoned();
                waypoint_time_ = std::chrono::steady_clock::now();
                state_ = ExplorerState::DO_AT_WAYPOINT;
              }
              break;
            case GoalManagerClient::State::NAVIGATION_FINISHED:
              RCLCPP_INFO(get_logger(), "Navigation succesfully finished with message %s",
                      gm_client_->get_result().status_message.c_str());

              failures_ = 0;
              return_failures_ = 0;
              pause_start_time_ = now();
              waypoint_time_ = std::chrono::steady_clock::now();
              state_ = ExplorerState::DO_AT_WAYPOINT;
              break;
            case GoalManagerClient::State::ACCEPTED_AND_NAVIGATING:
              {
                const auto now_steady = std::chrono::steady_clock::now();
                if (std::hypot(current_pose_.pose.position.x - progress_x_,
                    current_pose_.pose.position.y - progress_y_) > 0.5)
                {
                  progress_x_ = current_pose_.pose.position.x;
                  progress_y_ = current_pose_.pose.position.y;
                  progress_time_ = now_steady;
                } else if (now_steady - progress_time_ > std::chrono::duration<double>(
                    returning_ ? 0.75 * stuck_time_ : stuck_time_))
                {
                  // The robot does not move: abandon the goal, count it as visited and look
                  // for another one (on the way back, which is known ground, a quarter sooner)
                  RCLCPP_WARN(get_logger(), "The robot is stuck: goal abandoned");
                  goal_abandoned();
                  waypoint_time_ = std::chrono::steady_clock::now();
                  state_ = ExplorerState::DO_AT_WAYPOINT;
                } else if (++opening_cycles_ >= 5) {
                  // Side openings that the robot passes by, to come back to them
                  opening_cycles_ = 0;
                  look_for_openings();
                }
              }
              break;
            default:
              break;
          }
        }
        break;

      case ExplorerState::DO_AT_WAYPOINT:
        if (gm_client_->get_state() != GoalManagerClient::State::IDLE) {
          gm_client_->reset();
        }
        {  
          if (find_goal()){
            RCLCPP_INFO(get_logger(), "Goal sent");
            state_ = ExplorerState::EXPLORING;
            no_goal_cycles_ = 0;
          } else if (++no_goal_cycles_ > 100) {
            // No goal for 10 s: the map has nothing else to offer
            RCLCPP_INFO(get_logger(), "All map completed");
            state_ = ExplorerState::FINISHED;
          }
          break;
        }

      case ExplorerState::FINISHED:
        RCLCPP_INFO(get_logger(), "Exploration has been finished");
        state_ = ExplorerState::IDLE;
        completed_ = true;
        if (gm_client_->get_state() != GoalManagerClient::State::IDLE) {
          gm_client_->reset();
        }
        break;

      case ExplorerState::ERROR:
        break;
    }
  }

} // namespace easynav