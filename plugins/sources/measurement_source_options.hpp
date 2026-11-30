#pragma once

#include <rpp_cpp/context.hpp>
#include <rpp_cpp/plugin.hpp>
#include <rpp_interfaces/field_layout.hpp>
#include <rpp_ros2/measurement_helpers.hpp>
#include <Eigen/Cholesky>

#include <array>
#include <cmath>
#include <initializer_list>
#include <string>
#include <vector>
#include <tuple>

namespace rpp_ros2::sources
{
// Bit order matches the fifteen navigation coordinates in MeasurementValues.
constexpr std::uint16_t position_mask = (1u << 0) | (1u << 1) | (1u << 2);  // x, y, z
constexpr std::uint16_t orientation_mask = (1u << 3) | (1u << 4) | (1u << 5);  // roll, pitch, yaw
constexpr std::uint16_t linear_velocity_mask = (1u << 6) | (1u << 7) | (1u << 8);  // vx, vy, vz
constexpr std::uint16_t angular_velocity_mask = (1u << 9) | (1u << 10) | (1u << 11);  // vroll, vpitch, vyaw
constexpr std::uint16_t acceleration_mask = (1u << 12) | (1u << 13) | (1u << 14);  // ax, ay, az
constexpr std::uint16_t pose_mask = position_mask | orientation_mask;
constexpr std::uint16_t twist_mask = linear_velocity_mask | angular_velocity_mask;

inline std::uint16_t channel_mask(const std::string& channel)
{
  if (channel == "pose") {return pose_mask;}
  if (channel == "twist") {return twist_mask;}
  if (channel == "orientation") {return orientation_mask;}
  if (channel == "angular_velocity") {return angular_velocity_mask;}
  if (channel == "linear_acceleration") {return acceleration_mask;}
  return 0;
}

using ParameterDescription = rpp::params::ParameterDescription;
using SourceSample = std::tuple<rpp::ListConst<double>, rpp::ListConst<double>, std::uint64_t, std::uint8_t>;
using MeasurementValues = std::array<double, 15>;
using MeasurementCovariance = Eigen::Matrix<double, 15, 15>;

inline std::vector<ParameterDescription> source_parameters(const std::string& channel,
  std::initializer_list<ParameterDescription> specific = {})
{
  std::vector<ParameterDescription> parameters{
    ParameterDescription::create<std::string>("runtime_group", "default"),
    ParameterDescription::create<std::string>("runtime_node_name", "rpp_measurement_sources"),
    ParameterDescription::create<std::string>("parameter_prefix", ""),
    ParameterDescription::create<std::string>("channel", channel),
    ParameterDescription::create<std::string>("topic", ""),
    ParameterDescription::create<std::string>("resource", "base"),
    ParameterDescription::create<std::string>("world_frame", "map"),
    ParameterDescription::create<std::string>("body_frame", "base_link"),
    ParameterDescription::create<std::vector<bool>>("axes", std::vector<bool>{}),
    ParameterDescription::create<std::int64_t>("queue_size", 128),
    ParameterDescription::create<bool>("two_d_mode", false)};
  parameters.insert(parameters.end(), specific.begin(), specific.end());
  return parameters;
}

// Only the concrete decoder asks for its own extra parameters. The prefix is
// optional ROS configuration; channel stays component-local so several channels
// can share the same sensor settings without overriding each other.
class SourceParameters
{
public:
  SourceParameters(const rpp::ComponentContext& context, rclcpp::Node& node)
  : context_(context), node_(node), prefix_(context.get_parameter<std::string>("parameter_prefix"))
  {
    const auto separator = prefix_.find_last_of('.');
    if (separator != std::string::npos) {parent_ = prefix_.substr(0, separator);}
  }

  template<class Value>
  Value get(const std::string& name, bool shared = false) const
  {
    auto value = context_.get_parameter<Value>(name);
    if (shared && !parent_.empty()) {value = ros_parameter(parent_ + "." + name, value);}
    return prefix_.empty() ? value : ros_parameter(prefix_ + "." + name, value);
  }

private:
  template<class Value>
  Value ros_parameter(const std::string& name, const Value& fallback) const
  {
    if (node_.has_parameter(name)) {return node_.get_parameter(name).get_value<Value>();}
    return ros_helpers::parameter(node_, name, fallback);
  }
  const rpp::ComponentContext& context_;
  rclcpp::Node& node_;
  std::string prefix_, parent_;
};

struct SourceOptions
{
  std::string channel, topic, resource, world, body, imu_world, pose_child, source_frame;
  std::uint16_t selection{0};
  std::size_t capacity{128};
  double unknown_covariance_variance{1e-9};
  std::array<double, 36> covariance{};
  bool relative{false}, differential{false}, remove_gravity{false}, two_d{false};
};

inline SourceOptions common_options(const rpp::ComponentContext& context, rclcpp::Node& node,
  std::uint16_t supported, std::initializer_list<const char*> channels)
{
  SourceParameters parameters(context, node);
  SourceOptions options;
  options.channel = context.get_parameter<std::string>("channel");
  bool known_channel = false;
  for (const auto channel : channels) {known_channel |= options.channel == channel;}
  if (!known_channel) {throw std::invalid_argument("Invalid channel for this ROS measurement source");}
  options.topic = parameters.get<std::string>("topic");
  options.resource = parameters.get<std::string>("resource", true);
  options.world = parameters.get<std::string>("world_frame", true);
  options.body = parameters.get<std::string>("body_frame", true);
  options.two_d = parameters.get<bool>("two_d_mode", true);
  const auto capacity = parameters.get<std::int64_t>("queue_size");
  const bool world_coordinates = (supported & pose_mask) || options.two_d;
  if (capacity < 1 || capacity > 4096 || options.resource.empty() || options.body.empty() ||
    (world_coordinates && (options.world.empty() || options.world == options.body))) {
    throw std::invalid_argument("Invalid ROS source frames, resource or queue size");
  }
  options.capacity = static_cast<std::size_t>(capacity);
  auto axes = parameters.get<std::vector<bool>>("axes");
  if (axes.empty()) {
    axes.resize(15);
    for (std::size_t role = 0; role < 15; ++role) {axes[role] = supported & (1u << role);}
  }
  if (axes.size() != 15) {throw std::invalid_argument("ROS source axes must contain fifteen flags");}
  for (std::size_t role = 0; role < 15; ++role) {
    if (!axes[role]) {continue;}
    if (!(supported & (1u << role))) {throw std::invalid_argument("Unsupported coordinate in ROS source axes");}
    options.selection |= 1u << role;
  }
  options.imu_world = options.world;
  options.pose_child = options.body;
  return options;
}

inline void pose_options(const SourceParameters& parameters, SourceOptions& options)
{
  options.relative = parameters.get<bool>("relative");
  options.differential = parameters.get<bool>("differential");
  if (options.relative && options.differential) {
    throw std::invalid_argument("A pose source cannot be both relative and differential");
  }
}

inline void configured_covariance(const SourceParameters& parameters, SourceOptions& options)
{
  const auto values = parameters.get<std::vector<double>>("covariance");
  if (values.empty() && options.topic.empty()) {return;}
  if (values.size() != 6 && values.size() != 36) {
    throw std::invalid_argument("A ROS measurement without covariance needs six diagonal or 36 row-major covariance values");
  }
  Eigen::Matrix<double, 6, 6> covariance;
  for (std::size_t row = 0; row < 6; ++row) {
    for (std::size_t column = 0; column < 6; ++column) {
      const double value = values.size() == 6 ? (row == column ? values[row] : 0.0) : values[row * 6 + column];
      if (!std::isfinite(value)) {throw std::invalid_argument("Configured covariance must be finite");}
      options.covariance[row * 6 + column] = value;
      covariance(row, column) = value;
    }
  }
  Eigen::LDLT<Eigen::Matrix<double, 6, 6>> factor(covariance);
  if (!covariance.isApprox(covariance.transpose(), 1e-12) || factor.info() != Eigen::Success || !factor.isPositive()) {
    throw std::invalid_argument("Configured covariance must be symmetric and positive semidefinite");
  }
}
}  // namespace rpp_ros2::sources
