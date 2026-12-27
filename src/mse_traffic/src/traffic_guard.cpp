#include "traffic.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace mse_traffic
{
using Twist = geometry_msgs::msg::Twist;

class Guard : public rclcpp::Node
{
  struct Robot
  {
    std::string name;
    Twist command;
    double received = -1.0;
    rclcpp::Subscription<Twist>::SharedPtr sub;
    rclcpp::Publisher<Twist>::SharedPtr pub;
    bool limited = false;
  };

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  std::vector<Robot> robots_;
  Traffic traffic_;
  rclcpp::TimerBase::SharedPtr timer_;

public:
  Guard()
  : Node("traffic_guard"), tf_(get_clock()), listener_(tf_, this, false),
    robots_(declare_parameter<std::vector<std::string>>("robot_names").size()),
    traffic_(robots_.size())
  {
    const auto names = get_parameter("robot_names").as_string_array();
    if (names.empty()) {throw std::invalid_argument("robot_names is empty");}
    for (size_t i = 0; i < names.size(); ++i) {
      auto & r = robots_[i];
      r.name = names[i];
      r.pub = create_publisher<Twist>("/" + r.name + "/cmd_vel", 1);
      r.sub = create_subscription<Twist>(
        "/" + r.name + "/cmd_vel_nav", 1, [this, i](const Twist & msg) {
          robots_[i].command = msg;
          robots_[i].received = now().seconds();
        });
    }
    timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::milliseconds(50), [this]() {update();});
  }

private:
  void update()
  {
    const auto stamp = now();
    const double time = stamp.seconds();
    std::vector<Motion> fleet;
    std::vector<Twist> commands(robots_.size());
    for (size_t i = 0; i < robots_.size(); ++i) {
      const auto & r = robots_[i];
      // 控制器结束、取消或超时后不重放旧命令。
      if (time >= r.received && time - r.received < 0.30 &&
        std::isfinite(r.command.linear.x) && std::isfinite(r.command.angular.z))
      {
        commands[i].linear.x = r.command.linear.x;
        commands[i].angular.z = r.command.angular.z;
      }
      try {
        const auto tf = tf_.lookupTransform("map", r.name + "/base_footprint", tf2::TimePointZero);
        const auto & p = tf.transform.translation;
        const auto & q = tf.transform.rotation;
        const auto yaw = 2 * std::atan2(q.z, q.w);
        if (std::abs((stamp - rclcpp::Time(tf.header.stamp)).seconds()) > max_pose_age ||
          !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(yaw))
        {
          break;
        }
        const double v = commands[i].linear.x;
        fleet.push_back({{p.x, p.y}, {v * std::cos(yaw), v * std::sin(yaw)}});
      } catch (const tf2::TransformException &) {
        break;
      }
    }
    if (fleet.size() != robots_.size()) {
      for (auto & r : robots_) {r.pub->publish(Twist{});}
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "等待全队定位，保持停车");
      return;
    }
    const auto limits = traffic_.limits(fleet, time);
    for (size_t i = 0; i < robots_.size(); ++i) {
      auto & r = robots_[i];
      commands[i].linear.x *= limits[i];
      r.pub->publish(commands[i]);
      if (r.limited != (limits[i] < 1.0)) {
        r.limited = limits[i] < 1.0;
        RCLCPP_INFO(get_logger(), "%.2f s %s %s", time, r.name.c_str(),
          r.limited ? "会车限速或让行" : "解除会车限制");
      }
    }
  }
};
}  // namespace mse_traffic

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mse_traffic::Guard>());
  rclcpp::shutdown();
  return 0;
}
