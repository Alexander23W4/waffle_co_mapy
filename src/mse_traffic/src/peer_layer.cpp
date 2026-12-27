#include "traffic.hpp"
#include <nav2_costmap_2d/layer.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace mse_traffic
{
class PeerLayer : public nav2_costmap_2d::Layer
{
  std::vector<std::string> frames_;
  std::vector<Point> centers_;

public:
  void onInitialize() override
  {
    declareParameter("peer_frames", rclcpp::ParameterType::PARAMETER_STRING_ARRAY);
    auto node = node_.lock();
    if (!node || !node->get_parameter(getFullName("peer_frames"), frames_)) {
      throw std::runtime_error("Missing peer_frames");
    }
    enabled_ = current_ = true;
  }

  bool isClearable() override {return false;}
  void reset() override {}  // 保留上一帧的范围，下一次更新会重绘。

  void updateBounds(
    double x, double y, double, double * x0, double * y0, double * x1, double * y1) override
  {
    const auto include = [&](Point p) {
        *x0 = std::min(*x0, p.x - radius);
        *y0 = std::min(*y0, p.y - radius);
        *x1 = std::max(*x1, p.x + radius);
        *y1 = std::max(*y1, p.y + radius);
      };
    // 把旧位置也交给 Nav2 重绘，让底层的墙体和未知区域自然恢复。
    for (auto p : centers_) {include(p);}
    centers_.clear();
    for (const auto & frame : frames_) {
      try {
        const auto tf = tf_->lookupTransform(
          layered_costmap_->getGlobalFrameID(), frame, tf2::TimePointZero);
        const auto age = (clock_->now() - rclcpp::Time(tf.header.stamp)).seconds();
        if (std::abs(age) > max_pose_age) {continue;}
        const Point p{tf.transform.translation.x, tf.transform.translation.y};
        if ((p - Point{x, y}).norm() <= 2.0) {
          centers_.push_back(p);
          include(p);
        }
      } catch (const tf2::TransformException &) {
        // 初始化阶段各车的 SLAM 依次上线。缺少定位时由速度节点停车。
      }
    }
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & grid, int x0, int y0, int x1, int y1) override
  {
    for (auto p : centers_) {
      int left, bottom, right, top;
      grid.worldToMapNoBounds(p.x - radius, p.y - radius, left, bottom);
      grid.worldToMapNoBounds(p.x + radius, p.y + radius, right, top);
      for (int y = std::max(y0, bottom); y < std::min(y1, top + 1); ++y) {
        for (int x = std::max(x0, left); x < std::min(x1, right + 1); ++x) {
          Point cell;
          grid.mapToWorld(x, y, cell.x, cell.y);
          if ((cell - p).norm() <= radius) {
            grid.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
          }
        }
      }
    }
  }
};
}  // namespace mse_traffic
PLUGINLIB_EXPORT_CLASS(mse_traffic::PeerLayer, nav2_costmap_2d::Layer)
