#pragma once

#include "measurement_queue.hpp"
#include <rpp_ros2/adapter_runtime.hpp>
#include <algorithm>
#include <map>
#include <optional>
#include <sstream>
#include <limits>
#include <utility>

namespace rpp_ros2::sources
{
// One typed ROS subscription can feed several logical channels. It keeps ROS
// ownership and timestamps; each channel has its own retained numeric queue.
template<class Decoder>
class MeasurementSubscription : public std::enable_shared_from_this<MeasurementSubscription<Decoder>>
{
public:
  using Message = typename Decoder::Message;

  MeasurementSubscription(std::shared_ptr<AdapterRuntime> runtime, SourceOptions options)
  : runtime_(std::move(runtime)), node_(runtime_->node()), options_(std::move(options)),
    configured_selection_(options_.selection), decoder_(options_, runtime_)
  {options_.selection = 0;}

  void attach(const std::shared_ptr<MeasurementQueue>& target)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    targets_.erase(std::remove_if(targets_.begin(), targets_.end(),
      [](const auto& entry) {return entry.expired();}), targets_.end());
    targets_.push_back(target);
  }

  void activate(const std::shared_ptr<MeasurementQueue>& target)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!any_active()) {reset_history();}
    decoder_.reset_channel(target->channel);
    target->clear();
    target->active.store(true, std::memory_order_release);
    update_selection();
  }

  void deactivate(const std::shared_ptr<MeasurementQueue>& target)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    target->active.store(false, std::memory_order_release);
    target->clear();
    update_selection();
    if (!any_active()) {reset_history();}
  }

  void start()
  {
    const auto weak = this->weak_from_this();
    auto qos = rclcpp::SensorDataQoS();
    qos.keep_last(options_.capacity);
    subscription_ = node_.create_subscription<Message>(options_.topic, qos,
      [weak](typename Message::ConstSharedPtr message) {
        if (auto self = weak.lock()) {self->receive(std::move(message));}
      });
  }

  std::string topic() const {return subscription_->get_topic_name();}

private:
  bool any_active() const
  {return options_.selection != 0;}

  void update_selection()
  {
    options_.selection = 0;
    for (const auto& entry : targets_) {
      if (auto target = entry.lock()) {
        if (target->active.load(std::memory_order_acquire)) {
          options_.selection |= configured_selection_ & channel_mask(target->channel);
        }
      }
    }
  }

  void reset_history()
  {
    decoder_.reset();
    for (const auto& entry : targets_) {if (auto target = entry.lock()) {target->clear();}}
  }

  bool ready()
  {
    const bool active = any_active();
    const auto now = node_.now().nanoseconds();
    if (!active || now < 0 || (previous_now_ && static_cast<std::uint64_t>(now) < *previous_now_)) {reset_history();}
    previous_now_ = now < 0 ? std::nullopt : std::optional<std::uint64_t>(now);
    return active && now >= 0;
  }

  void receive(typename Message::ConstSharedPtr message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ready()) {return;}
    std::optional<std::uint64_t> time;
    if constexpr (Decoder::stamped) {time = ros_helpers::timestamp(message->header.stamp);}
    else {
      // Unstamped messages use reception time, not dispatch time.
      if (ros_helpers::timestamp(*previous_now_)) {time = previous_now_;}
    }
    if (!time) {warn("Invalid measurement timestamp"); return;}
    decode(*message, *time);
  }

  void decode(const Message& message, std::uint64_t time)
  {
    // Preserve acquisition time for TF, decoder history, and the numeric sample.
    // The consumer's regular update decides when a future sample is due.
    const auto stamp = ros_helpers::timestamp(time).value();
    decoder_.decode(message, stamp,
      [this, time](const char* channel, std::uint16_t available,
        const MeasurementValues& values, const MeasurementCovariance& covariance) {
        for (const auto& item : targets_) {
          if (auto target = item.lock()) {
            if (target->channel != channel) {continue;}
            warn_rejection(target->push(available, values, covariance, time), *target);
          }
        }
      });
  }

  void warn_rejection(PushResult result, const MeasurementQueue& target)
  {
    const char* reason = "Measurement rejected";
    switch (result) {
      case PushResult::accepted:
      case PushResult::skipped: return;
      case PushResult::invalid_values: reason = "Invalid measurement values"; break;
      case PushResult::invalid_covariance: reason = "Invalid measurement covariance"; break;
      case PushResult::queue_full: reason = "Unread measurement queue is full"; break;
      case PushResult::retained_pool_full: reason = "Measurement sample pool exhausted (queued or retained buffers)"; break;
    }
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000,
      "%s: sample discarded (topic '%s', channel '%s', capacity %zu)",
      reason, options_.topic.c_str(), target.channel.c_str(), target.samples.size());
  }

  void warn(const char* message)
  {
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "%s (%s)", message, options_.topic.c_str());
  }

  std::shared_ptr<AdapterRuntime> runtime_;
  rclcpp::Node& node_;
  SourceOptions options_;
  const std::uint16_t configured_selection_;
  Decoder decoder_;
  std::mutex mutex_;
  std::vector<std::weak_ptr<MeasurementQueue>> targets_;
  std::optional<std::uint64_t> previous_now_;
  typename rclcpp::Subscription<Message>::SharedPtr subscription_;
};

template<class Decoder>
std::shared_ptr<MeasurementSubscription<Decoder>> acquire_subscription(
  const std::shared_ptr<AdapterRuntime>& runtime, const SourceOptions& options)
{
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<MeasurementSubscription<Decoder>>> subscriptions;
  // The template fixes the message type. All conversion settings except channel
  // participate in this key, so incompatible decoders never share a subscription.
  std::ostringstream key;
  key.precision(std::numeric_limits<double>::max_digits10);
  key << runtime.get() << '\n' << options.topic << '\n' << options.resource << '\n'
      << options.world << '\n' << options.body << '\n' << options.imu_world << '\n'
      << options.pose_child << '\n' << options.source_frame << '\n' << options.selection << '\n'
      << options.capacity << '\n' << options.unknown_covariance_variance << '\n'
      << options.relative << options.differential << options.remove_gravity << options.two_d;
  for (const auto value : options.covariance) {key << '\n' << value;}
  std::lock_guard<std::mutex> lock(mutex);
  auto& entry = subscriptions[key.str()];
  auto subscription = entry.lock();
  if (!subscription) {
    subscription = std::make_shared<MeasurementSubscription<Decoder>>(runtime, options);
    subscription->start();
    entry = subscription;
  }
  return subscription;
}
}  // namespace rpp_ros2::sources
