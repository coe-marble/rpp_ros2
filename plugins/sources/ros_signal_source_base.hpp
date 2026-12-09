#pragma once

#include <rpp_cpp/plugin.hpp>
#include <rpp_ros2/ros_source_endpoint.hpp>
#include <rosidl_runtime_cpp/traits.hpp>
#include <rpp_plugin_types/rpp_interfaces/SignalSource.hpp>
#include "measurement_subscription.hpp"

namespace rpp_ros2::sources
{
// Only lifecycle and numeric buffering are shared. Decoder fixes the ROS message
// type, callback, and parameter description at compile time.
template<class Decoder>
class RosSignalSourceBase : public rpp_interfaces::SignalSource, public RosSourceEndpoint
{
public:
  static inline const std::vector<ParameterDescription> PARAMETERS = Decoder::parameters();

  rpp::CallbackResult on_configure(const rpp::ComponentContext& context) override
  {
    auto runtime = acquire_adapter_runtime(context.get_parameter<std::string>("runtime_node_name"),
      rclcpp::NodeOptions{}, context.get_parameter<std::string>("runtime_group"));
    auto options = Decoder::options(context, runtime->node());
    auto queue = std::make_shared<MeasurementQueue>(
      options, context.get_parameter<std::vector<double>>("measurement_covariance_override"));
    std::shared_ptr<MeasurementSubscription<Decoder>> subscription;
    if (!queue->layout.fields().empty()) {
      subscription = acquire_subscription<Decoder>(runtime, options);
      subscription->attach(queue);
    }
    subscription_ = std::move(subscription);
    queue_ = std::move(queue);
    return {};
  }

  rpp::CallbackResult on_activate() override
  {
    if (!queue_) {return rpp::CallbackResult::failure("Configure the ROS source first");}
    if (subscription_) {subscription_->activate(queue_);}
    return {};
  }

  rpp::CallbackResult on_deactivate() override
  {
    if (subscription_) {subscription_->deactivate(queue_);}
    return {};
  }

  rpp::CallbackResult on_cleanup() override
  {
    on_deactivate();
    subscription_.reset();
    queue_.reset();
    return {};
  }

  rpp_interfaces::FieldList::Const getDesc() override
  {
    if (!queue_) {throw std::logic_error("Configure the ROS source first");}
    return queue_->layout.description();
  }

  std::string source_topic() const override
  {return subscription_ ? subscription_->topic() : std::string{};}

  std::string source_topic_type() const override
  {return rosidl_generator_traits::name<typename Decoder::Message>();}

  SourceSample read() override
  {
    if (queue_) {return queue_->read();}
    const rpp::ListConst<double> empty{capnp::List<double>::Reader{}};
    return {empty, empty, 0, rpp_interfaces::contract::CODE_NOT_READY};
  }

private:
  std::shared_ptr<MeasurementQueue> queue_;
  std::shared_ptr<MeasurementSubscription<Decoder>> subscription_;
};
}  // namespace rpp_ros2::sources
