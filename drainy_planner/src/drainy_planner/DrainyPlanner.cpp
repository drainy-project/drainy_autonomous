// Copyright 2026 Intelligent Robotics Lab

#include "drainy_planner/DrainyPlanner.hpp"

namespace easynav
{

struct GridNode
{
  int x, y;
  double cost;
  double priority;
  bool operator>(const GridNode & other) const
  {
    return priority > other.priority;
  }
};

double heuristic(int x1, int y1, int x2, int y2)
{
  return hypot(x2 - x1, y2 - y1);
}

std::vector<std::pair<int, int>> neighbors8 = {
  {-1, -1}, {-1, 0}, {-1, 1},
  {0, -1}, {0, 1},
  {1, -1}, {1, 0}, {1, 1}
};

double get_height(const nav_msgs::msg::Path & path)
{
  double sum = 0.0;

  if (path.poses.size() < 2) {
    return 0.0;
  }
   
  for (size_t i = 1; i < path.poses.size(); ++i) {
    sum += path.poses[i].pose.position.z;
  }
  return (sum/path.poses.size());
}

double compute_path_length(const nav_msgs::msg::Path & path)
{
  double total_length = 0.0;

  if (path.poses.size() < 2) {
    return 0.0;
  }

  for (size_t i = 1; i < path.poses.size(); ++i) {
    const auto & p1 = path.poses[i - 1].pose.position;
    const auto & p2 = path.poses[i].pose.position;

    double dx = p2.x - p1.x;
    double dy = p2.y - p1.y;
    total_length += std::sqrt(dx * dx + dy * dy);
  }

  return total_length;
}


DrainyPlanner::DrainyPlanner()
{
  NavState::register_printer<nav_msgs::msg::Path>(
    [](const nav_msgs::msg::Path & path) {
      std::ostringstream ret;

      ret << "{ " << rclcpp::Time(path.header.stamp).seconds() << " } Path with " <<
        path.poses.size() << " poses and length " <<
        compute_path_length(path) << " m. Avg height: " << get_height(path);

      return ret.str();
    });
}

void
DrainyPlanner::on_initialize()
{
  auto node = get_node();
  const auto & plugin_name = get_plugin_name();

  node->declare_parameter<double>(plugin_name + ".robot_radius", 0.3);
  node->declare_parameter<double>(plugin_name + ".clearance_distance", 0.2);
  node->declare_parameter<bool>(plugin_name + ".replanning", false);

  node->get_parameter<double>(plugin_name + ".robot_radius", robot_radius_);
  node->get_parameter<double>(plugin_name + ".clearance_distance", clearance_distance_);
  node->get_parameter<bool>(plugin_name + ".replanning", replanning_);

  path_pub_ = get_node()->create_publisher<nav_msgs::msg::Path>(
    node->get_name() + std::string("/") + plugin_name + "/path", 10);
}

void
DrainyPlanner::update(NavState & nav_state)
{
  current_path_.poses.clear();

  if (!nav_state.has("goals")) {return;}
  if (!nav_state.has("robot_pose")) {return;}

  const auto & goals = nav_state.get<nav_msgs::msg::Goals>("goals");

  if (goals.goals.empty()) {
    nav_state.set("path", current_path_);
    return;
  }

  if (!nav_state.has("map")) {
    RCLCPP_WARN(get_node()->get_logger(), "DrainyPlanner::update map map not found");
    return;
  }

  DrainyMap map_typed;
  if (nav_state.has("map")) {
    map_typed = nav_state.get<DrainyMap>("map");
  } else {
    RCLCPP_WARN(get_node()->get_logger(), "There is yet no a map");
    return;
  }

  const auto & robot_pose = nav_state.get<nav_msgs::msg::Odometry>("robot_pose");
  const auto & goal = goals.goals.front().pose;
  const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();

  double map_height;

  if (nav_state.has("height")){
    map_height = nav_state.get<double>("height");
  } else {
    map_height = robot_pose.pose.pose.position.z;
  }
  

  const auto clock_type = get_node()->get_clock()->get_clock_type();
  rclcpp::Time latest_stamp(robot_pose.header.stamp, clock_type);
  if (rclcpp::Time(goals.goals.front().header.stamp,
      latest_stamp.get_clock_type()) > latest_stamp)
  {
    latest_stamp = rclcpp::Time(goals.goals.front().header.stamp, latest_stamp.get_clock_type());
  }

  if (goals.header.frame_id != tf_info.map_frame) {
    RCLCPP_WARN(get_node()->get_logger(),
      "DrainyPlanner::update goals frame is not map (%s)", goals.header.frame_id.c_str());
    return;
  }

  // if (!downsampled_map->check_bounds_metric(goal.position.x, goal.position.y)) {
  //   RCLCPP_WARN(get_node()->get_logger(),
  //     "DrainyPlanner::update goal (%lf, %lf) outside the map", goal.position.x, goal.position.y);
  //   return;
  // }
  std::vector<geometry_msgs::msg::Pose> poses;

    poses = a_star_path(
      map_typed,
      robot_pose.pose.pose,
      goal,
      map_typed.resolution(),
      map_height);
    if (!poses.empty()) {
      current_path_.header.stamp = latest_stamp;
      current_path_.header.frame_id = goals.header.frame_id;

      for (const auto & pose : poses) {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.frame_id = goals.header.frame_id;
        pose_stamped.header.stamp = latest_stamp;
        pose_stamped.pose = pose;
        current_path_.poses.push_back(pose_stamped);
      }


      if (path_pub_->get_subscription_count() > 0) {
        path_pub_->publish(current_path_);
      }
    }
  nav_state.set("path", current_path_);
}


// bool
// DrainyPlanner::isFreeWithClearance(
//   const SimpleMap & map,
//   int cx, int cy,
//   double clearance_cells)
// {
//   int width = map.width();
//   int height = map.height();
//   int rad = std::ceil(clearance_cells);

//   for (int dx = -rad; dx <= rad; ++dx) {
//     for (int dy = -rad; dy <= rad; ++dy) {
//       int nx = cx + dx;
//       int ny = cy + dy;
//       if (nx < 0 || ny < 0 || nx >= width || ny >= height) {continue;}
//       if (std::hypot(dx, dy) <= clearance_cells && map.at(nx, ny)) {
//         return false;
//       }
//     }
//   }
//   return true;
// }

std::vector<geometry_msgs::msg::Pose>
DrainyPlanner::a_star_path(
  const DrainyMap & map,
  const geometry_msgs::msg::Pose & start,
  const geometry_msgs::msg::Pose & goal,
  double resolution,
  double map_height)
{
  RCLCPP_DEBUG(get_node()->get_logger(), "Running A* ============");
  RCLCPP_DEBUG(get_node()->get_logger(), "Path from (%lf m, %lf m) ->  (%lf m, %lf m)",
    start.position.x, start.position.y,
    goal.position.x, goal.position.y);

  int width = map.width();
  int height = map.height();

  // Cells of the occupancy map (the same indices that the maps manager fills)
  auto [sx, sy] = map.world_metric_to_cell(start.position.x, start.position.y);
  auto [gx, gy] = map.world_metric_to_cell(goal.position.x, goal.position.y);

  RCLCPP_DEBUG(get_node()->get_logger(), "Path from (%d, %d) ->  (%d, %d)",
    sx, sy, gx, gy);

  std::priority_queue<GridNode, std::vector<GridNode>, std::greater<GridNode>> open;
  std::unordered_map<int, std::pair<int, int>> came_from;
  std::unordered_map<int, double> cost_so_far;

  auto idx = [&](int x, int y) {return y * width + x;};

  open.push({sx, sy, 0.0, heuristic(sx, sy, gx, gy)});
  cost_so_far[idx(sx, sy)] = 0.0;

  double min_clearance = (robot_radius_ + clearance_distance_) / resolution;

  // Cells that the robot cannot cross: the obstacles and the cells closer to them than the
  // robot radius plus the clearance. The start and the goal are always allowed.
  std::vector<uint8_t> blocked(static_cast<size_t>(width) * height, 0);
  const int rad = static_cast<int>(std::ceil(min_clearance));
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      if (map.get_data(idx(x, y)) != 100) {continue;}
      for (int dy = -rad; dy <= rad; ++dy) {
        for (int dx = -rad; dx <= rad; ++dx) {
          const int nx = x + dx;
          const int ny = y + dy;
          if (nx < 0 || ny < 0 || nx >= width || ny >= height) {continue;}
          if (hypot(dx, dy) <= min_clearance) {blocked[idx(nx, ny)] = 1;}
        }
      }
    }
  }
  if (sx >= 0 && sy >= 0 && sx < width && sy < height) {blocked[idx(sx, sy)] = 0;}
  if (gx >= 0 && gy >= 0 && gx < width && gy < height) {blocked[idx(gx, gy)] = 0;}

  while (!open.empty()) {
    auto current = open.top();
    open.pop();

    if (current.x == gx && current.y == gy) {break;}

    for (auto [dx, dy] : neighbors8) {
      int nx = current.x + dx;
      int ny = current.y + dy;
      if (nx < 0 || ny < 0 || nx >= width || ny >= height) {continue;}

      if (blocked[idx(nx, ny)]) {continue;}

      double new_cost = cost_so_far[idx(current.x, current.y)] + hypot(dx, dy);
      int nid = idx(nx, ny);

      if (cost_so_far.find(nid) == cost_so_far.end() || new_cost < cost_so_far[nid]) {
        cost_so_far[nid] = new_cost;
        double priority = new_cost + heuristic(nx, ny, gx, gy);
        open.push({nx, ny, new_cost, priority});
        came_from[nid] = {current.x, current.y};
      }
    }
  }

  std::vector<geometry_msgs::msg::Pose> path;
  int cx = gx, cy = gy;
  while (came_from.find(idx(cx, cy) ) != came_from.end()) {
    geometry_msgs::msg::Pose pose;

    auto [px, py] = map.world_cell_to_metric(cx, cy);
    pose.position.x = px;
    pose.position.y = py;
    pose.position.z = map_height;
    pose.orientation = goal.orientation;

    path.push_back(pose);

    RCLCPP_DEBUG(get_node()->get_logger(), "\t(%d, %d) = (%lf m, %lf m)",
      cx, cy, px, py);

    std::tie(cx, cy) = came_from[idx(cx, cy)];
  }
  std::reverse(path.begin(), path.end());

  // The path ends at the goal itself, not at the corner of its cell: the goal tolerance is
  // not much bigger than a cell.
  if (!path.empty()) {
    path.back().position.x = goal.position.x;
    path.back().position.y = goal.position.y;
  }

  if (path.empty()) {
    /// TO DO - Quitar cuando tengamos el explorer
    geometry_msgs::msg::Pose pose;
    pose.position.x = goal.position.x;
    pose.position.y = goal.position.y;
    pose.position.z = map_height;
    pose.orientation = goal.orientation;
    /// 
    path.push_back(pose);
    // path.push_back(goal);
  }

  return path;
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::DrainyPlanner, easynav::PlannerMethodBase)