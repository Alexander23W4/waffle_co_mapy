#include "mapping.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace mse
{
class MapMerge : public rclcpp::Node
{
public:
  MapMerge()
  : Node("map_merge"), tf_(get_clock()), listener_(tf_, this, false)
  {
    const auto names = declare_parameter<std::vector<std::string>>("robot_names");
    if (names.empty()) {
      throw std::invalid_argument("robot_names cannot be empty");
    }
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    publisher_ = create_publisher<Grid>("/map", qos);
    layers_.resize(names.size());
    for (size_t i = 0; i < names.size(); ++i) {
      const auto frame = names[i] + "/map";
      subscriptions_.push_back(create_subscription<Grid>(
        "/" + frame, qos, [this, i, frame](Grid::ConstSharedPtr msg) {
          if (msg->header.frame_id != frame) {
            RCLCPP_ERROR(get_logger(), "Unexpected map frame on /%s", frame.c_str());
            return;
          }
          layers_[i].grid = msg;
          dirty_ = true;
        }));
    }
    // 合并相邻的多车更新。静止时保留最后一次完整结果供迟加入的订阅者读取。
    timer_ = create_wall_timer(std::chrono::milliseconds(250), [this]() {update();});
  }

private:
  void update()
  {
    if (!dirty_) {
      return;
    }
    try {
      for (auto & layer : layers_) {
        if (!layer.grid) {
          return;
        }
        layer.map_from_robot_map = planar(tf_.lookupTransform(
          "map", layer.grid->header.frame_id, tf2::TimePointZero).transform);
      }
      auto grid = merge(layers_);
      grid.header.stamp = now();
      grid.info.map_load_time = grid.header.stamp;
      publisher_->publish(grid);
      RCLCPP_INFO_ONCE(get_logger(), "Merged %zu maps into /map", layers_.size());
      dirty_ = false;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Waiting for TF: %s", e.what());
    } catch (const std::invalid_argument & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000, "Cannot merge: %s", e.what());
      dirty_ = false;
    }
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  rclcpp::Publisher<Grid>::SharedPtr publisher_;
  std::vector<rclcpp::Subscription<Grid>::SharedPtr> subscriptions_;
  std::vector<Layer> layers_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool dirty_ = false;
};
}  // namespace mse

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mse::MapMerge>());
  rclcpp::shutdown();
  return 0;
}
