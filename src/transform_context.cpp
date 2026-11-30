#include <rpp_ros2/transform_context.hpp>

#include <map>
#include <mutex>
#include <utility>

namespace rpp_ros2
{
TransformContext::TransformContext(std::shared_ptr<AdapterRuntime> runtime)
: runtime_(std::move(runtime)),
  buffer_(runtime_->node().get_clock()),
  listener_(buffer_, tf2_ros::TransformListener::RequiredInterfaces(runtime_->node()), false) {}

std::shared_ptr<TransformContext> acquire_transform_context(
  const std::shared_ptr<AdapterRuntime>& runtime)
{
  static std::mutex mutex;
  static std::map<AdapterRuntime*, std::weak_ptr<TransformContext>> contexts;
  std::lock_guard<std::mutex> lock(mutex);
  auto& entry = contexts[runtime.get()];
  auto context = entry.lock();
  if (!context) {context = std::make_shared<TransformContext>(runtime); entry = context;}
  return context;
}
}  // namespace rpp_ros2
