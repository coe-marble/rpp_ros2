#pragma once

#include <rpp_cpp/plugin.hpp>
#include <rpp_plugin_types/rpp_interfaces/SignalSink.hpp>
#include <rpp_interfaces/field_layout.hpp>
#include <rpp_ros2/adapter_runtime.hpp>
#include <rpp_ros2/measurement_helpers.hpp>

#include <atomic>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <vector>
#include <utility>

namespace rpp_ros2::detail
{
// Output supplies one concrete ROS message type and its semantic field layout.
// Only dispatch() touches ROS. Native write() uses prepared storage and a
// nonblocking lock; lifecycle changes fence dispatch before discarding commands.
template<class Output>
class SignalSinkBase : public rpp_interfaces::SignalSink
{
  struct State
  {
    std::shared_ptr<AdapterRuntime> runtime;
    typename rclcpp::Publisher<typename Output::Message>::SharedPtr publisher;
    rclcpp::TimerBase::SharedPtr timer;
    rpp_interfaces::FieldLayout layout;
    typename Output::Message message;
    std::vector<std::vector<double>> values;
    std::vector<std::uint64_t> stamps;
    std::vector<double> zero;
    std::mutex mutex;
    std::atomic<std::uint64_t> now_ns{0};
    std::size_t head{0}, count{0}, dimensions{3};
    std::uint64_t timeout_ns{0};
    std::optional<std::uint64_t> last_published;
    bool active{false}, stop_on_timeout{true}, stop_requested{false};

    bool publish(const std::vector<double>& values, std::uint64_t time)
    {
      Output::assign(values, dimensions, message);
      if constexpr (Output::stamped) {
        const auto stamp = ros_helpers::timestamp(time);
        if (!stamp) {return false;}
        message.header.stamp = *stamp;
      }
      publisher->publish(message);
      return true;
    }

    void dispatch()
    {
      std::lock_guard<std::mutex> lock(mutex);
      const auto current = runtime->node().now().nanoseconds();
      if (current < 0) {count = 0; last_published.reset(); return;}
      const auto time = static_cast<std::uint64_t>(current);
      if (time < now_ns.load(std::memory_order_relaxed)) {
        count = 0; last_published.reset();
        if (active && stop_on_timeout) {publish(zero, time);}
      }
      now_ns.store(time, std::memory_order_release);
      if (stop_requested) {
        publish(zero, time);
        stop_requested = false;
      }
      if (!active) {return;}
      while (count) {
        const auto stamp = stamps[head];
        if (stamp > time) {break;}  // Future commands wait for the configured ROS clock.
        if (time - stamp < timeout_ns) {
          if (publish(values[head], stamp)) {last_published = stamp;}
        }
        head = (head + 1) % values.size();
        --count;
      }
      if (last_published && time >= *last_published && time - *last_published >= timeout_ns) {
        if (stop_on_timeout) {publish(zero, time);}
        last_published.reset();
      }
    }
  };

public:
  using ParameterDescription = rpp::params::ParameterDescription;
  RPP_PARAMETERS(
    ParameterDescription::create<std::string>("runtime_group", "default"),
    ParameterDescription::create<std::string>("runtime_node_name", "rpp_command_sinks"),
    ParameterDescription::create<std::string>("topic"),
    ParameterDescription::create<std::string>("resource"),
    ParameterDescription::create<std::string>("frame", "base_link"),
    ParameterDescription::create<std::int64_t>("dimensions", 3),
    ParameterDescription::create<std::int64_t>("queue_size", 16),
    ParameterDescription::create<double>("timeout_sec", 0.5),
    ParameterDescription::create<double>("publish_frequency", 100.0),
    ParameterDescription::create<bool>("stop_on_timeout", true)
  )

  rpp::CallbackResult on_configure(const rpp::ComponentContext& context) override
  {
    auto next = std::make_shared<State>();
    const auto topic = context.get_parameter<std::string>("topic");
    const auto resource = context.get_parameter<std::string>("resource");
    const auto frame = context.get_parameter<std::string>("frame");
    const auto dimensions = context.get_parameter<std::int64_t>("dimensions");
    const auto capacity = context.get_parameter<std::int64_t>("queue_size");
    const auto timeout = context.get_parameter<double>("timeout_sec");
    const auto frequency = context.get_parameter<double>("publish_frequency");
    if (topic.empty() || resource.empty() || frame.empty() || (dimensions != 2 && dimensions != 3) ||
      capacity < 1 || capacity > 4096 || !std::isfinite(timeout) || timeout <= 0 || timeout > 1e9 ||
      !std::isfinite(frequency) || frequency <= 0 || frequency > 1e9) {
      return rpp::CallbackResult::failure("Invalid ROS command sink topic, resource, dimensions, capacity or timing");
    }
    next->dimensions = static_cast<std::size_t>(dimensions);
    next->timeout_ns = std::max<std::uint64_t>(1, static_cast<std::uint64_t>(timeout * 1e9));
    next->stop_on_timeout = context.get_parameter<bool>("stop_on_timeout");
    next->layout = Output::layout(resource, frame, next->dimensions);
    if constexpr (Output::stamped) {next->message.header.frame_id = frame;}
    next->values.resize(static_cast<std::size_t>(capacity), std::vector<double>(next->layout.size()));
    next->stamps.resize(static_cast<std::size_t>(capacity));
    next->zero.resize(next->layout.size());
    next->runtime = acquire_adapter_runtime(context.get_parameter<std::string>("runtime_node_name"),
      rclcpp::NodeOptions{}, context.get_parameter<std::string>("runtime_group"));
    next->publisher = next->runtime->node().template create_publisher<typename Output::Message>(topic, rclcpp::QoS(10));
    const std::weak_ptr<State> weak = next;
    next->timer = next->runtime->node().create_wall_timer(
      std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / frequency)),
      [weak] {if (auto state = weak.lock()) {state->dispatch();}});
    state_ = std::move(next);
    return {};
  }

  rpp_interfaces::FieldList::Const getDesc() override
  {
    if (!state_) {throw std::logic_error("Configure the ROS sink first");}
    return state_->layout.description();
  }

  std::uint8_t write(rpp::ListConst<double> values, std::uint64_t timeNs) override
  {
    namespace c = rpp_interfaces::contract;
    if (!state_) {return c::CODE_NOT_READY;}
    auto& state = *state_;
    std::unique_lock<std::mutex> lock(state.mutex, std::try_to_lock);
    if (!lock.owns_lock()) {return c::CODE_BUDGET_EXCEEDED;}
    if (!state.active) {return c::CODE_NOT_READY;}
    if (values.size() != state.layout.size() || !state.layout.valid_row(values)) {return c::CODE_INVALID_INPUT;}
    if constexpr (Output::stamped) {
      if (!ros_helpers::timestamp(timeNs)) {return c::CODE_INVALID_INPUT;}
    }
    const auto current = state.now_ns.load(std::memory_order_acquire);
    if (current >= timeNs && current - timeNs >= state.timeout_ns) {return c::CODE_STALE_INPUT;}
    if (state.count == state.values.size()) {return c::CODE_BUDGET_EXCEEDED;}
    const auto slot = (state.head + state.count) % state.values.size();
    for (std::size_t index = 0; index < values.size(); ++index) {state.values[slot][index] = values[index];}
    state.stamps[slot] = timeNs;
    ++state.count;
    return c::CODE_OK;
  }

  rpp::CallbackResult on_activate() override
  {
    if (!state_) {return rpp::CallbackResult::failure("Configure the ROS sink first");}
    std::lock_guard<std::mutex> lock(state_->mutex);
    const auto time = state_->runtime->node().now().nanoseconds();
    if (time < 0) {return rpp::CallbackResult::failure("Negative ROS clock time");}
    state_->now_ns.store(static_cast<std::uint64_t>(time), std::memory_order_release);
    state_->head = state_->count = 0;
    state_->last_published.reset();
    state_->active = true;
    return {};
  }
  rpp::CallbackResult on_deactivate() override
  {
    if (state_) {
      std::lock_guard<std::mutex> lock(state_->mutex);
      if (state_->active && state_->last_published && state_->stop_on_timeout) {state_->stop_requested = true;}
      state_->active = false;
      state_->count = 0;
      state_->last_published.reset();
    }
    return {};
  }
  rpp::CallbackResult on_cleanup() override {on_deactivate(); state_.reset(); return {};}

private:
  std::shared_ptr<State> state_;
};
}  // namespace rpp_ros2::detail
