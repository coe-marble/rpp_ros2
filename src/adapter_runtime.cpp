#include <rpp_ros2/adapter_runtime.hpp>

#include <map>
#include <atomic>
#include <chrono>
#include <mutex>
#include <stdexcept>

namespace rpp_ros2
{
namespace
{
std::mutex registry_mutex;
std::map<std::string, std::weak_ptr<AdapterRuntime>> runtimes;
}

struct AdapterRuntime::State
{
  rclcpp::Node* node{nullptr};
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr owned_node;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::atomic<bool> stop{false};

  ~State()
  {
    executor.reset();
    owned_node.reset();
    if (context) {context->shutdown("Last ROS adapter released");}
  }
};

AdapterRuntime::AdapterRuntime(rclcpp::Node& host) : state_(std::make_shared<State>())
{
  // The application owns the node and spins its executor.
  state_->node = &host;
}

AdapterRuntime::AdapterRuntime(const std::string& node_name, const rclcpp::NodeOptions& options)
: state_(std::make_shared<State>())
{
  if (node_name.empty()) {throw std::invalid_argument("A ROS adapter node name is required");}
  auto node_options = options;
  // Reuse an initialized caller context. Standalone RPP hosts without ROS get
  // a private context; only that context is shut down by this runtime.
  if (!node_options.context()->is_valid()) {
    state_->context = std::make_shared<rclcpp::Context>();
    state_->context->init(0, nullptr);
    node_options.context(state_->context);
  }
  state_->owned_node = std::make_shared<rclcpp::Node>(node_name, node_options);
  state_->node = state_->owned_node.get();
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = node_options.context();
  state_->executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
  state_->executor->add_node(state_->owned_node);
  executor_thread_ = std::thread([state = state_] {
    while (!state->stop.load(std::memory_order_acquire) && state->node->get_node_base_interface()->get_context()->is_valid()) {
      state->executor->spin_once(std::chrono::milliseconds(50));
    }
  });
}

AdapterRuntime::~AdapterRuntime()
{
  if (!state_->executor) {return;}
  state_->stop.store(true, std::memory_order_release);
  state_->executor->cancel();
  // A final subscription callback may release the last adapter handle. Its
  // captured State keeps ROS alive until spin() exits, without joining itself.
  if (executor_thread_.get_id() == std::this_thread::get_id()) {executor_thread_.detach();}
  else {executor_thread_.join();}
}

rclcpp::Node& AdapterRuntime::node() const {return *state_->node;}

std::shared_ptr<AdapterRuntime> acquire_adapter_runtime(
  const std::string& node_name, const rclcpp::NodeOptions& options, const std::string& group)
{
  if (node_name.empty()) {throw std::invalid_argument("A ROS adapter node name is required");}
  std::lock_guard<std::mutex> lock(registry_mutex);
  auto& entry = runtimes[group];
  auto runtime = entry.lock();
  if (!runtime) {
    runtime = std::shared_ptr<AdapterRuntime>(new AdapterRuntime(node_name, options));
    entry = runtime;
  }
  return runtime;
}

std::shared_ptr<AdapterRuntime> bind_adapter_runtime(rclcpp::Node& host, const std::string& group)
{
  std::lock_guard<std::mutex> lock(registry_mutex);
  auto& entry = runtimes[group];
  if (auto runtime = entry.lock()) {
    if (&runtime->node() != &host) {
      throw std::invalid_argument("ROS adapter runtime group '" + group + "' already has another host");
    }
    return runtime;
  }
  auto runtime = std::shared_ptr<AdapterRuntime>(new AdapterRuntime(host));
  entry = runtime;
  return runtime;
}
}  // namespace rpp_ros2
