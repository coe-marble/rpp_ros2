#pragma once

#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <string>
#include <thread>

namespace rpp_ros2
{
// A process-local ROS service. Handles cross ordinary native C++ calls, never RPC.
// A host binding borrows its node; the host must close its plugins before the node.
class AdapterRuntime
{
public:
  ~AdapterRuntime();
  rclcpp::Node& node() const;

private:
  friend std::shared_ptr<AdapterRuntime> acquire_adapter_runtime(
    const std::string&, const rclcpp::NodeOptions&, const std::string&);
  friend std::shared_ptr<AdapterRuntime> bind_adapter_runtime(rclcpp::Node&, const std::string&);
  struct State;
  explicit AdapterRuntime(rclcpp::Node& host);
  explicit AdapterRuntime(const std::string& node_name,
    const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  std::shared_ptr<State> state_;
  std::thread executor_thread_;
};

// Reuse the host binding, or lazily own one context/node/executor for this group.
// The registry lives in the shared library so separately loaded plugins share it.
std::shared_ptr<AdapterRuntime> acquire_adapter_runtime(
  const std::string& node_name,
  const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
  const std::string& group = "default");
std::shared_ptr<AdapterRuntime> bind_adapter_runtime(
  rclcpp::Node& host, const std::string& group = "default");
}  // namespace rpp_ros2
