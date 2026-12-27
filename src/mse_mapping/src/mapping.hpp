#pragma once

#include <cmath>
#include <vector>
#include <geometry_msgs/msg/transform.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace mse
{
using Scan = sensor_msgs::msg::LaserScan;
using Grid = nav_msgs::msg::OccupancyGrid;

struct Pose
{
  double x = 0, y = 0, yaw = 0;

  Pose operator*(const Pose & b) const
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return {x + c * b.x - s * b.y, y + s * b.x + c * b.y, yaw + b.yaw};
  }

  Pose inverse() const
  {
    return Pose{0, 0, -yaw} * Pose{-x, -y, 0};
  }
};

inline Pose planar(const geometry_msgs::msg::Transform & t)
{
  return {t.translation.x, t.translation.y, 2 * std::atan2(t.rotation.z, t.rotation.w)};
}

struct Layer
{
  Grid::ConstSharedPtr grid;
  Pose map_from_robot_map;
};

void filter(Scan & scan, const std::vector<Pose> & peers, double radius);
Grid merge(const std::vector<Layer> & layers);
}  // namespace mse
