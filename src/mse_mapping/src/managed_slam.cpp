// 让 SLAM 的发布线程在 ROS 上下文有效时退出。节点和算法仍使用系统的异步 SLAM Toolbox。
#include <chrono>
#include <csignal>
#include <cstdio>
#include <memory>
#include <stdexcept>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <slam_toolbox/slam_toolbox_async.hpp>

namespace
{
volatile std::sig_atomic_t stop_requested = 0;

void request_stop(int)
{
  stop_requested = 1;
}

void run()
{
  using State = lifecycle_msgs::msg::State;
  auto node = std::make_shared<slam_toolbox::AsynchronousSlamToolbox>(rclcpp::NodeOptions{});
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    // 按实际时间等待。Gazebo 暂停或先退出时，不能依赖 /clock 唤醒。
    while (!stop_requested && rclcpp::ok()) {
      executor.spin_once(std::chrono::milliseconds(50));
    }
    executor.remove_node(node->get_node_base_interface());
  }

  // 与生命周期服务共用同一线程。兼容初始化途中退出和外部管理器已停用的情况。
  if (node->get_current_state().id() == State::PRIMARY_STATE_ACTIVE) {
    if (node->deactivate().id() != State::PRIMARY_STATE_INACTIVE) {
      throw std::runtime_error("SLAM deactivation failed");
    }
  }
  if (node->get_current_state().id() == State::PRIMARY_STATE_INACTIVE) {
    if (node->cleanup().id() != State::PRIMARY_STATE_UNCONFIGURED) {
      throw std::runtime_error("SLAM cleanup failed");
    }
  }
  if (node->get_current_state().id() != State::PRIMARY_STATE_FINALIZED &&
    node->shutdown().id() != State::PRIMARY_STATE_FINALIZED)
  {
    throw std::runtime_error("SLAM shutdown failed");
  }
  RCLCPP_INFO(node->get_logger(), "SLAM lifecycle finalized");
}
}  // namespace

int main(int argc, char ** argv)
{
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  rclcpp::init(argc, argv, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
  int result = 0;
  try {
    run();
  } catch (const std::exception & error) {
    std::fprintf(stderr, "SLAM lifecycle error: %s\n", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
