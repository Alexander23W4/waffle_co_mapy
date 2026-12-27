#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace mse_traffic
{
constexpr double radius = 0.24;  // 与 Nav2 的圆形车体一致，单位 m
constexpr double stop_distance = 2 * radius + 0.08;
constexpr double max_pose_age = 0.30;

struct Point
{
  double x, y;
  Point operator-(Point b) const {return {x - b.x, y - b.y};}
  double dot(Point b) const {return x * b.x + y * b.y;}
  double norm() const {return std::hypot(x, y);}
};

struct Motion
{
  Point position;
  Point velocity;  // 待发送的线速度投影到 map，包含倒车
};

// 沿当前速度预判会车。短时优先权仅用于提前让行，最后的距离检查始终有效。
inline bool conflict(Point delta, Point relative)
{
  const double rate = delta.dot(relative);
  if (rate <= 0.0) {return false;}
  const double t = std::min(1.8, rate / relative.dot(relative));
  return (delta - Point{relative.x * t, relative.y * t}).norm() < stop_distance + 0.07;
}

// 按接近分量限速，允许驶离、切向绕行和原地转向。
inline double scale(double distance, double closing)
{
  if (closing <= 0.0) {return 1.0;}
  return std::clamp((distance - stop_distance) / (0.8 * closing), 0.0, 1.0);
}

class Traffic
{
  // 按全队同一顺序仲裁，避免三车循环等待。每次连续会车限时让行，留出恢复窗口。
  struct Encounter
  {
    double until = 0.0;
  };
  std::vector<std::vector<Encounter>> pairs_;

public:
  explicit Traffic(size_t count) : pairs_(count, std::vector<Encounter>(count)) {}

  std::vector<double> limits(const std::vector<Motion> & fleet, double now)
  {
    std::vector<double> result(fleet.size(), 1.0);
    for (size_t i = 0; i < fleet.size(); ++i) {
      for (size_t j = i + 1; j < fleet.size(); ++j) {
        const auto & a = fleet[i];
        const auto & b = fleet[j];
        auto & until = pairs_[i][j].until;
        const auto d = b.position - a.position;
        const double distance = d.norm();
        if (distance < 1e-6) {
          result[i] = result[j] = 0.0;
          continue;
        }
        const double va = d.dot(a.velocity) / distance;
        const double vb = -d.dot(b.velocity) / distance;
        if (distance > 1.6) {until = 0.0;}
        if (va > 0.01 && vb > 0.01 && conflict(d, a.velocity - b.velocity) &&
          (until == 0.0 || now >= until + 2.0))
        {
          until = now + 2.5;
        }
        if (now < until && va > 0.0 && vb > 0.0) {
          result[j] = 0.0;
        }
        result[i] = std::min(result[i], scale(distance, va));
        result[j] = std::min(result[j], scale(distance, vb));
      }
    }
    return result;
  }
};
}  // namespace mse_traffic
