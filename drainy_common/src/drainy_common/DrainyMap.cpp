// Copyright 2026 Intelligent Robotics Lab

#include <algorithm>
#include "drainy_common/DrainyMap.hpp"

namespace easynav
{

std::vector<std::pair<int, int>> mask_neighbors = {
  {1, 1}, {1, 0}, {1, -1},
  {0, 1}, {0, 0}, {0, -1},
  {-1, 1}, {-1, 0}, {-1, -1}
};

DrainyMap::DrainyMap()
: width_(0), height_(0), resolution_(1.0), origin_x_(0.0), origin_y_(0.0), data_()
{}

void
DrainyMap::initialize(
  double m_width, double m_height, double resolution,
  double origin_x, double origin_y)
{
  width_ = m_width / resolution;
  height_ = m_height / resolution;
  resolution_ = resolution;
  origin_x_ = origin_x;
  origin_y_ = origin_y;
  data_.assign(width_ * height_, -1);
}

uint8_t 
DrainyMap::get_data(int index) const
{
  if (index > 0){
    return data_[index];
  } else {
    std::cerr << "Out of bounds" << std::endl;
    return 0;
  }
  
}

std::pair<double, double>
DrainyMap::world_cell_to_metric(int x, int y) const
{
  double map_origin_x = origin_x_ - resolution_ * (width_ / 2);
  double map_origin_y = origin_y_ - resolution_ * (height_ / 2);

  double mx = map_origin_x + (static_cast<double>(x) + 0.1) * resolution_;
  double my = map_origin_y + (static_cast<double>(y) + 0.1) * resolution_;
  return {mx, my};
}

std::pair<double, double>
DrainyMap::cell_to_metric(int x, int y) const
{
  double mx = origin_x_ + (static_cast<double>(x) + 0.1) * resolution_;
  double my = origin_y_ + (static_cast<double>(y) + 0.1) * resolution_;
  return {mx, my};
}

std::pair<int, int>
DrainyMap::metric_to_cell(double mx, double my) const
{
    double wx = mx - origin_x_;
    double wy = my - origin_y_;

    int x = static_cast<int>((wx) / resolution_);
    int y = static_cast<int>((wy) / resolution_);

  return {x, y};
}

std::pair<int, int>
DrainyMap::world_metric_to_cell(double mx, double my) const
{
    double map_origin_x = origin_x_ - resolution_ * (width_ / 2);
    double map_origin_y = origin_y_ - resolution_ * (height_ / 2);

    double wx = mx - map_origin_x;
    double wy = my - map_origin_y;

    int x = static_cast<int>((wx) / resolution_);
    int y = static_cast<int>((wy) / resolution_);

  return {x, y};
}

void
DrainyMap::from_pc2(const sensor_msgs::msg::PointCloud2 msg, 
  geometry_msgs::msg::Pose pose,
  double confidence_lenght)
{
  auto [px, py] = world_metric_to_cell(pose.position.x, pose.position.y);
  const int w = static_cast<int>(width_);
  const int h = static_cast<int>(height_);
  auto inside = [&](int x, int y) {return x >= 0 && y >= 0 && x < w && y < h;};

  // First, the cells with points: they are the obstacles of this cloud
  std::vector<uint8_t> obstacle(data_.size(), 0);
  std::vector<std::pair<int, int>> obstacle_cells;
  for (sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x"),
      iter_y(msg, "y"), iter_z(msg, "z");
      iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
  {
    if (std::isnan(*iter_x) || std::isnan(*iter_y) || std::isnan(*iter_z)) {
      continue;
    }

    auto [gx, gy] = world_metric_to_cell(*iter_x, *iter_y);
    if (inside(gx, gy) && !obstacle[gy * w + gx]) {
      obstacle[gy * w + gx] = 1;
      obstacle_cells.push_back({gx, gy});
    }
  }

  // The cloud is the whole map around the robot: inside the area that it covers, a cell that
  // was an obstacle and has no points now is not one anymore (it was seen from another
  // altitude, as the floor before the takeoff). Outside that area the obstacles are kept.
  if (!obstacle_cells.empty()) {
    int min_x = w, max_x = -1, min_y = h, max_y = -1;
    for (auto [gx, gy] : obstacle_cells) {
      min_x = std::min(min_x, gx);
      max_x = std::max(max_x, gx);
      min_y = std::min(min_y, gy);
      max_y = std::max(max_y, gy);
    }
    for (int y = min_y; y <= max_y; ++y) {
      for (int x = min_x; x <= max_x; ++x) {
        if (data_[y * w + x] == 100 && !obstacle[y * w + x]) {data_[y * w + x] = 255;}
      }
    }
  }

  // Then, the free space between the robot and each obstacle. A ray stops at the first
  // obstacle that it finds, so the cells behind a wall are not marked as free and the
  // obstacles are not erased by the rays that go to farther points. With the robot outside the
  // map there is nothing to trace, and a ray from a very far position would take seconds.
  for (auto [gx, gy] : obstacle_cells) {
    if (!inside(px, py)) {break;}
    auto ray_cells = ray_trace(px, py, gx, gy);
    int last_x = px, last_y = py;
    for (auto [cx, cy] : ray_cells) {
      if (!inside(cx, cy) || obstacle[cy * w + cx]) {break;}
      // Diagonal step between two obstacles: the ray would slip through the wall
      if (cx != last_x && cy != last_y && inside(cx, last_y) && inside(last_x, cy) &&
        obstacle[last_y * w + cx] && obstacle[cy * w + last_x]) {break;}
      data_[cy * w + cx] = 0;
      last_x = cx;
      last_y = cy;
    }
  }

  for (auto [gx, gy] : obstacle_cells) {
    data_[gy * w + gx] = 100;
  }
  
  // for (int i = 0; i < static_cast<int>(confidence_lenght / resolution_); ++i){
  //   for (auto [dx, dy] : mask_neighbors){
  //     int x = px + dx * i;
  //     int y = py + dy * i;
  //     int index = y * width_ + x;
  //     data_[index] = 0;
  //   }
  // }

}

std::vector<std::pair<int, int>>
DrainyMap::ray_trace(int gx, int gy, int px, int py) const
{
  std::vector<std::pair<int, int>> cells;
  
  int dx = std::abs(px - gx);
  int dy = std::abs(py - gy);
  int sx = (gx < px) ? 1 : -1;
  int sy = (gy < py) ? 1 : -1;
  int err = dx - dy;
  
  int x = gx;
  int y = gy;
  
  while (true) {
    cells.push_back({x, y});
    
    if (x == px && y == py) {
      break;
    }
    
    int e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x += sx;
    }
    if (e2 < dx) {
      err += dx;
      y += sy;
    }
  }
  
  return cells;
}

void
DrainyMap::to_occupancy_grid(nav_msgs::msg::OccupancyGrid & grid_msg) const
{
  grid_msg.info.width = static_cast<uint32_t>(width_);
  grid_msg.info.height = static_cast<uint32_t>(height_);
  grid_msg.info.resolution = static_cast<float>(resolution_);

  grid_msg.info.origin.position.x = origin_x_ - resolution_ * (width_ / 2);
  grid_msg.info.origin.position.y = origin_y_ - resolution_ * (height_ / 2);
  grid_msg.info.origin.position.z = 0.0;
  grid_msg.info.origin.orientation.x = 0.0;
  grid_msg.info.origin.orientation.y = 0.0;
  grid_msg.info.origin.orientation.z = 0.0;
  grid_msg.info.origin.orientation.w = 1.0;

  if (grid_msg.data.size() != width_ * height_) {
    grid_msg.data.resize(width_ * height_);
  }

  for (size_t idx = 0; idx < data_.size(); ++idx) {
    grid_msg.data[idx] = data_[idx];
  }
}

void
DrainyMap::from_occupancy_grid(const nav_msgs::msg::OccupancyGrid & grid_msg)
{
  initialize(
    grid_msg.info.width * grid_msg.info.resolution,
    grid_msg.info.height * grid_msg.info.resolution,
    grid_msg.info.resolution,
    grid_msg.info.origin.position.x + grid_msg.info.resolution * (grid_msg.info.width / 2),
    grid_msg.info.origin.position.y + grid_msg.info.resolution * (grid_msg.info.height / 2));

  for (size_t y = 0; y < height_; ++y) {
    for (size_t x = 0; x < width_; ++x) {
      size_t idx = y * width_ + x;
      int8_t val = grid_msg.data[idx];
      data_[idx] = val;
    }
  }
}

void
DrainyMap::print(bool view_data) const
{
  std::cerr << "===== DrainyMap Metadata: =====\n";
  std::cerr << "  Size: " << width_ << " x " << height_ << "\n";
  std::cerr << "  Size: " << width_ * resolution_ << " x (m) " << height_ * resolution_<< " (m) \n";
  std::cerr << "  Resolution: " << resolution_ << " m/cell\n";
  std::cerr << "  Origin: (" << origin_x_ << ", " << origin_y_ << ")\n";

  if (!view_data) {return;}

  std::cerr << "----- DrainyMap Data: -----\n";
  for (size_t y = 0; y < height_; ++y) {
    for (size_t x = 0; x < width_; ++x) {
      int index = y * width_ + x;
      double mx = origin_x_ + (x + 0.5) * resolution_;
      double my = origin_y_ + (y + 0.5) * resolution_;
      std::cerr << "[" << x << ", " << y << "][" << mx << ", " << my << "] "
                << static_cast<int>(data_[index]) << "\n";
    }
  }
}

// bool
// DrainyMap::save_to_file(const std::string & path) const
// {
//   std::ofstream out(path);
//   if (!out.is_open()) {
//     return false;
//   }

//   out << width_ << " " << height_ << " "
//       << resolution_ << " "
//       << origin_x_ << " " << origin_y_ << "\n";

//   for (size_t i = 0; i < data_.size(); ++i) {
//     out << (data_[i] ? "1" : "0");
//     if (i + 1 < data_.size()) {
//       out << " ";
//     }
//   }

//   out << "\n";
//   return true;
// }

}  // namespace easynav