#pragma once

#include "pose_measurement_decoder.hpp"
#include "twist_measurement_decoder.hpp"
#include <nav_msgs/msg/odometry.hpp>

namespace rpp_ros2::sources
{
class OdometryDecoder
{
public:
  using Message = nav_msgs::msg::Odometry;
  static constexpr bool stamped = true;
  OdometryDecoder(const SourceOptions& options, const std::shared_ptr<AdapterRuntime>& runtime)
  : pose_(options, runtime), twist_(options, runtime) {}

  static std::vector<ParameterDescription> parameters()
  {
    return source_parameters("pose", {
      ParameterDescription::create<bool>("relative", false),
      ParameterDescription::create<bool>("differential", false)});
  }

  static SourceOptions options(const rpp::ComponentContext& context, rclcpp::Node& node)
  {
    auto result = common_options(context, node, pose_mask | twist_mask, {"pose", "twist"});
    pose_options(SourceParameters(context, node), result);
    return result;
  }

  void reset() {pose_.reset();}
  void reset_channel(const std::string& channel) {pose_.reset_channel(channel);}

  template<class Emit>
  void decode(const Message& message, const builtin_interfaces::msg::Time& stamp, Emit&& emit)
  {
    // Each part converts independently: unavailable pose TF must not discard twist.
    pose_.decode_pose(message.pose.pose, message.pose.covariance, message.header.frame_id,
      message.child_frame_id, stamp, emit);
    twist_.decode_twist(message.twist.twist, message.twist.covariance, message.child_frame_id, stamp, emit);
  }

private:
  PoseDecoder<true, true> pose_;
  TwistDecoder<true, true> twist_;
};
}  // namespace rpp_ros2::sources
