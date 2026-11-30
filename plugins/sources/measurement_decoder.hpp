#pragma once

#include "measurement_source_options.hpp"
#include <rpp_ros2/transform_context.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <limits>
#include <optional>
#include <utility>

namespace rpp_ros2::sources
{
inline std::array<double, 15> absent()
{std::array<double, 15> values; values.fill(std::numeric_limits<double>::quiet_NaN()); return values;}
inline bool orientation(const geometry_msgs::msg::Quaternion& quaternion,
  std::array<double, 15>& values, std::array<double, 4>& raw)
{
  raw = {quaternion.x, quaternion.y, quaternion.z, quaternion.w};
  double norm = 0.0; for (const auto value : raw) {norm += value * value;}
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3) {return false;}
  tf2::Matrix3x3(tf2::Quaternion(raw[0], raw[1], raw[2], raw[3])).getRPY(values[3], values[4], values[5]);
  return true;
}
inline Eigen::Matrix3d rotation(const tf2::Transform& transform)
{
  Eigen::Matrix3d result;
  for (int row = 0; row < 3; ++row) {for (int column = 0; column < 3; ++column) {result(row, column) = transform.getBasis()[row][column];}}
  return result;
}
inline Eigen::Matrix3d skew(const Eigen::Vector3d& v)
{
  Eigen::Matrix3d result;
  result << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return result;
}

// Shared math and TF access only. Message decoding lives in each concrete source.
class MeasurementDecoder
{
public:
  MeasurementDecoder(const SourceOptions& options, std::shared_ptr<AdapterRuntime> runtime)
  : options_(options), runtime_(std::move(runtime)), transforms_(acquire_transform_context(runtime_)) {}

protected:
  std::optional<tf2::Transform> transform(const std::string& target, const std::string& source,
    const builtin_interfaces::msg::Time& stamp) const
  {
    if (source.empty()) {return {};}
    if (source == target) {return tf2::Transform::getIdentity();}
    try {
      tf2::Transform value;
      tf2::fromMsg(transforms_->buffer().lookupTransform(target, source, rclcpp::Time(stamp, RCL_ROS_TIME)).transform, value);
      return value;
    } catch (const tf2::TransformException& error) {
      RCLCPP_WARN_THROTTLE(runtime_->node().get_logger(), *runtime_->node().get_clock(), 5000,
        "Measurement transform unavailable: %s", error.what());
      return {};
    }
  }
  const SourceOptions& options_;

private:
  std::shared_ptr<AdapterRuntime> runtime_;
  std::shared_ptr<TransformContext> transforms_;
};
}  // namespace rpp_ros2::sources
