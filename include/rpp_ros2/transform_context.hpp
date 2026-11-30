#pragma once

#include <rpp_ros2/adapter_runtime.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace rpp_ros2
{
// Adapters sharing a runtime also share one TF subscription/cache.
class TransformContext
{
public:
  explicit TransformContext(std::shared_ptr<AdapterRuntime> runtime);
  tf2_ros::Buffer& buffer() {return buffer_;}

private:
  std::shared_ptr<AdapterRuntime> runtime_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
};

std::shared_ptr<TransformContext> acquire_transform_context(
  const std::shared_ptr<AdapterRuntime>& runtime);
}  // namespace rpp_ros2
