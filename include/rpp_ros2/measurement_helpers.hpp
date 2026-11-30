#pragma once

#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <limits>
#include <string>

namespace rpp_ros2::ros_helpers
{
inline std::optional<std::uint64_t> timestamp(const builtin_interfaces::msg::Time& stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000) {return {};}
  return static_cast<std::uint64_t>(stamp.sec) * 1'000'000'000 + stamp.nanosec;
}

inline std::optional<builtin_interfaces::msg::Time> timestamp(std::uint64_t value)
{
  if (value / 1'000'000'000 > static_cast<std::uint64_t>(std::numeric_limits<std::int32_t>::max())) {return {};}
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<std::int32_t>(value / 1'000'000'000);
  stamp.nanosec = static_cast<std::uint32_t>(value % 1'000'000'000);
  return stamp;
}

template<class Value>
Value parameter(rclcpp::Node& node, const std::string& name, const Value& fallback)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return node.declare_parameter<Value>(name, fallback, descriptor);
}
inline double normalize_measurement_variance(double variance)
{return std::max(std::abs(variance), 1e-9);}
}  // namespace rpp_ros2::ros_helpers
