#pragma once

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/wrench.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <type_traits>

namespace rpp_ros2::messages
{
template<bool WithCovariance, bool Stamped>
struct Pose
{
  using Message = std::conditional_t<Stamped,
    std::conditional_t<WithCovariance, geometry_msgs::msg::PoseWithCovarianceStamped, geometry_msgs::msg::PoseStamped>,
    std::conditional_t<WithCovariance, geometry_msgs::msg::PoseWithCovariance, geometry_msgs::msg::Pose>>;

  template<class MessageReference>
  static decltype(auto) value(MessageReference& message)
  {
    if constexpr (WithCovariance && Stamped) {return (message.pose.pose);}
    else if constexpr (WithCovariance || Stamped) {return (message.pose);}
    else {return (message);}
  }

  template<class MessageReference>
  static decltype(auto) covariance(MessageReference& message)
  {
    static_assert(WithCovariance, "This ROS message has no covariance");
    if constexpr (Stamped) {return (message.pose.covariance);}
    else {return (message.covariance);}
  }
};

template<bool WithCovariance, bool Stamped>
struct Twist
{
  using Message = std::conditional_t<Stamped,
    std::conditional_t<WithCovariance, geometry_msgs::msg::TwistWithCovarianceStamped, geometry_msgs::msg::TwistStamped>,
    std::conditional_t<WithCovariance, geometry_msgs::msg::TwistWithCovariance, geometry_msgs::msg::Twist>>;

  template<class MessageReference>
  static decltype(auto) value(MessageReference& message)
  {
    if constexpr (WithCovariance && Stamped) {return (message.twist.twist);}
    else if constexpr (WithCovariance || Stamped) {return (message.twist);}
    else {return (message);}
  }

  template<class MessageReference>
  static decltype(auto) covariance(MessageReference& message)
  {
    static_assert(WithCovariance, "This ROS message has no covariance");
    if constexpr (Stamped) {return (message.twist.covariance);}
    else {return (message.covariance);}
  }
};

template<bool Stamped>
struct Wrench
{
  using Message = std::conditional_t<Stamped, geometry_msgs::msg::WrenchStamped, geometry_msgs::msg::Wrench>;
  template<class MessageReference>
  static decltype(auto) value(MessageReference& message)
  {
    if constexpr (Stamped) {return (message.wrench);}
    else {return (message);}
  }
};
}  // namespace rpp_ros2::messages
