#include "mapping.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace mse
{
class LaserFilter : public rclcpp::Node
{
  struct Robot
  {
    std::string name;
    rclcpp::Publisher<Scan>::SharedPtr publisher;
    rclcpp::Subscription<Scan>::SharedPtr subscription;
    Scan::UniquePtr pending;
    bool localized = false;
  };

public:
  LaserFilter()
  : Node("laser_footprint_filter"), tf_(get_clock()), listener_(tf_, this, false)
  {
    radius_ = declare_parameter("robot_radius", 0.24);
    const auto names = declare_parameter<std::vector<std::string>>("robot_names");
    if (names.empty() || !std::isfinite(radius_) || radius_ <= 0) {
      throw std::invalid_argument("robot_names and positive robot_radius are required");
    }
    robots_.resize(names.size());
    for (size_t i = 0; i < names.size(); ++i) {
      auto & robot = robots_[i];
      robot.name = names[i];
      robot.publisher = create_publisher<Scan>("/" + robot.name + "/scan_filtered", 5);
      robot.subscription = create_subscription<Scan>(
        "/" + robot.name + "/scan", rclcpp::SensorDataQoS(),
        [this, i](Scan::UniquePtr scan) {
          auto & r = robots_[i];
          if (scan->header.frame_id == r.name + "/base_scan") {
            r.pending = std::move(scan);
          }
        });
    }
    // 每车仅保留最新帧，等同一时间的里程计 TF 到达，不阻塞其他车的回调。
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {process();});
  }

private:
  Pose world_pose(Robot & robot, const std::string & frame, const rclcpp::Time & stamp)
  {
    const auto map = robot.name + "/map";
    const auto odom = robot.name + "/odom";
    // SLAM 收到首帧前没有 map → odom，按本仿真的零里程计初值启动。
    // 一旦有了校正，必须使用扫描时刻的 TF，不再回退到单位变换。
    if (!robot.localized) {
      robot.localized = tf_.canTransform(map, odom, tf2::TimePointZero);
    }
    if (robot.localized) {
      return planar(tf_.lookupTransform("world", frame, stamp).transform);
    }
    return planar(tf_.lookupTransform("world", map, stamp).transform) *
           planar(tf_.lookupTransform(odom, frame, stamp).transform);
  }

  void process()
  {
    for (auto & robot : robots_) {
      if (!robot.pending) {
        continue;
      }
      const auto & header = robot.pending->header;
      const rclcpp::Time stamp(header.stamp);
      try {
        const Pose laser_from_world = world_pose(robot, header.frame_id, stamp).inverse();
        std::vector<Pose> peers;
        for (auto & other : robots_) {
          if (&robot != &other) {
            peers.push_back(laser_from_world * world_pose(other, other.name + "/base_footprint", stamp));
          }
        }
        filter(*robot.pending, peers, radius_);
        robot.publisher->publish(std::move(robot.pending));
      } catch (const tf2::TransformException & e) {
        RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 3000, "Waiting for TF: %s", e.what());
      }
    }
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  double radius_;
  std::vector<Robot> robots_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace mse

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mse::LaserFilter>());
  rclcpp::shutdown();
  return 0;
}
