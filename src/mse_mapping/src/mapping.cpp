#include "mapping.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace mse
{
void filter(Scan & scan, const std::vector<Pose> & peers, double radius)
{
  // 只判断实测端点，保留同方向上位于队友前后方的墙和原始无效读数。
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    auto & r = scan.ranges[i];
    if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) {
      continue;
    }
    const double a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double x = r * std::cos(a), y = r * std::sin(a);
    for (const auto & peer : peers) {
      const double dx = x - peer.x, dy = y - peer.y;
      if (dx * dx + dy * dy <= radius * radius) {
        r = std::numeric_limits<float>::quiet_NaN();
        break;
      }
    }
  }
}

Grid merge(const std::vector<Layer> & layers)
{
  if (layers.empty()) {
    throw std::invalid_argument("no input maps");
  }
  Grid out;
  out.header.frame_id = "map";
  auto & info = out.info;
  std::vector<Pose> origins;
  double xmin = INFINITY, ymin = INFINITY, xmax = -INFINITY, ymax = -INFINITY;
  for (const auto & layer : layers) {
    if (!layer.grid) {
      throw std::invalid_argument("missing map");
    }
    const auto & m = layer.grid->info;
    if (m.width == 0 || m.height == 0 ||
      static_cast<size_t>(m.width) * m.height != layer.grid->data.size() ||
      !std::isfinite(m.resolution) || m.resolution <= 0 ||
      (info.resolution && m.resolution != info.resolution))
    {
      throw std::invalid_argument("invalid map or differing grid resolutions");
    }
    info.resolution = m.resolution;
    const auto & p = m.origin.position;
    const auto & q = m.origin.orientation;
    const Pose origin = layer.map_from_robot_map * Pose{p.x, p.y, 2 * std::atan2(q.z, q.w)};
    origins.push_back(origin);
    const double res = m.resolution;
    for (double x : {0.0, m.width * res}) {
      for (double y : {0.0, m.height * res}) {
        const auto corner = origin * Pose{x, y};
        if (!std::isfinite(corner.x) || !std::isfinite(corner.y)) {
          throw std::invalid_argument("invalid grid transform");
        }
        xmin = std::min(xmin, corner.x);
        xmax = std::max(xmax, corner.x);
        ymin = std::min(ymin, corner.y);
        ymax = std::max(ymax, corner.y);
      }
    }
  }

  // 将输出栅格固定在全局坐标系，输入地图扩展时保持同一组栅格中心。
  const double res = info.resolution;
  xmin = std::floor(xmin / res + 1e-6) * res;
  ymin = std::floor(ymin / res + 1e-6) * res;
  const double width = std::ceil((xmax - xmin) / res - 1e-6);
  const double height = std::ceil((ymax - ymin) / res - 1e-6);
  if (!(width > 0 && height > 0 && width * height <= 64000000)) {
    throw std::invalid_argument("invalid or oversized merged map, check TF");
  }
  info.width = static_cast<uint32_t>(width);
  info.height = static_cast<uint32_t>(height);
  info.origin.position.x = xmin;
  info.origin.position.y = ymin;
  info.origin.orientation.w = 1;
  out.data.assign(static_cast<size_t>(info.width) * info.height, -1);

  // 反向采样避免旋转时留下空洞。仅合并各车最新完整地图，不累积旧障碍。
  for (size_t k = 0; k < layers.size(); ++k) {
    const auto & src = *layers[k].grid;
    const auto inv = origins[k].inverse();
    const auto first = inv * Pose{xmin + 0.5 * res, ymin + 0.5 * res};
    const double c = std::cos(inv.yaw), s = std::sin(inv.yaw);
    for (size_t y = 0; y < info.height; ++y) {
      const double row_x = first.x / res - y * s;
      const double row_y = first.y / res + y * c;
      for (size_t x = 0; x < info.width; ++x) {
        const double u = row_x + x * c, v = row_y + x * s;
        if (u >= 0 && v >= 0 && u < src.info.width && v < src.info.height) {
          const size_t index = static_cast<size_t>(v) * src.info.width + static_cast<size_t>(u);
          auto & cell = out.data[y * info.width + x];
          cell = std::max(cell, src.data[index]);
        }
      }
    }
  }
  return out;
}
}  // namespace mse
