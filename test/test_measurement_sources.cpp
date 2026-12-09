#include <gtest/gtest.h>
#include "ros_imu_measurement_source.hpp"
#include "ros_odometry_measurement_source.hpp"
#include "ros_pose_measurement_source.hpp"
#include "ros_pose_stamped_measurement_source.hpp"
#include "ros_pose_with_covariance_measurement_source.hpp"
#include "ros_pose_with_covariance_stamped_measurement_source.hpp"
#include "ros_twist_measurement_source.hpp"
#include "ros_twist_stamped_measurement_source.hpp"
#include "ros_twist_with_covariance_measurement_source.hpp"
#include "ros_twist_with_covariance_stamped_measurement_source.hpp"
#include <rpp_ros2/message_variants.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rcl/time.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <type_traits>

namespace
{
namespace sources = rpp_ros2::sources;
namespace messages = rpp_ros2::messages;
namespace contract = rpp_interfaces::contract;

template<class Source>
bool has_parameter(const std::string& name)
{
  return std::any_of(Source::PARAMETERS.begin(), Source::PARAMETERS.end(),
    [&](const auto& parameter) {return parameter.name == name;});
}

template<class Source>
void check_unconfigured_source()
{
  Source source;
  EXPECT_TRUE(has_parameter<Source>("channel"));
  EXPECT_EQ(std::get<3>(source.read()), contract::CODE_NOT_READY);
  EXPECT_FALSE(source.on_activate().success);
  EXPECT_THROW(source.getDesc(), std::logic_error);
}

TEST(MeasurementSources, AllTypedVariantsCanBeConstructedWithoutStartingRos)
{
  EXPECT_FALSE(rclcpp::ok());
  check_unconfigured_source<RosPoseMeasurementSource>();
  check_unconfigured_source<RosPoseStampedMeasurementSource>();
  check_unconfigured_source<RosPoseWithCovarianceMeasurementSource>();
  check_unconfigured_source<RosPoseWithCovarianceStampedMeasurementSource>();
  check_unconfigured_source<RosTwistMeasurementSource>();
  check_unconfigured_source<RosTwistStampedMeasurementSource>();
  check_unconfigured_source<RosTwistWithCovarianceMeasurementSource>();
  check_unconfigured_source<RosTwistWithCovarianceStampedMeasurementSource>();
  check_unconfigured_source<RosImuMeasurementSource>();
  check_unconfigured_source<RosOdometryMeasurementSource>();
  EXPECT_FALSE(rclcpp::ok());
}

TEST(MeasurementSources, ParameterDescriptionsContainOnlyApplicableSettings)
{
  EXPECT_TRUE(has_parameter<RosImuMeasurementSource>("remove_gravity"));
  EXPECT_TRUE(has_parameter<RosImuMeasurementSource>("unknown_covariance_variance"));
  EXPECT_FALSE(has_parameter<RosImuMeasurementSource>("relative"));
  EXPECT_FALSE(has_parameter<RosImuMeasurementSource>("differential"));
  EXPECT_TRUE(has_parameter<RosOdometryMeasurementSource>("relative"));
  EXPECT_TRUE(has_parameter<RosPoseWithCovarianceStampedMeasurementSource>("differential"));
  EXPECT_FALSE(has_parameter<RosOdometryMeasurementSource>("remove_gravity"));
  EXPECT_FALSE(has_parameter<RosPoseWithCovarianceStampedMeasurementSource>("unknown_covariance_variance"));
  EXPECT_FALSE(has_parameter<RosTwistWithCovarianceStampedMeasurementSource>("relative"));
  EXPECT_FALSE(has_parameter<RosTwistWithCovarianceStampedMeasurementSource>("differential"));
  EXPECT_FALSE(has_parameter<RosTwistWithCovarianceStampedMeasurementSource>("remove_gravity"));
  EXPECT_FALSE(has_parameter<RosTwistWithCovarianceStampedMeasurementSource>("unknown_covariance_variance"));
  EXPECT_TRUE(has_parameter<RosTwistMeasurementSource>("covariance"));
  EXPECT_TRUE(has_parameter<RosTwistMeasurementSource>("source_frame"));
  EXPECT_TRUE(has_parameter<RosTwistStampedMeasurementSource>("covariance"));
  EXPECT_FALSE(has_parameter<RosTwistStampedMeasurementSource>("source_frame"));
  EXPECT_FALSE(has_parameter<RosTwistWithCovarianceStampedMeasurementSource>("covariance"));
}

template<bool WithCovariance, bool Stamped>
void check_message_access()
{
  using Pose = messages::Pose<WithCovariance, Stamped>;
  using Twist = messages::Twist<WithCovariance, Stamped>;
  typename Pose::Message pose;
  typename Twist::Message twist;
  Pose::value(pose).position.x = 4.0;
  Pose::value(pose).orientation.w = 1.0;
  Twist::value(twist).angular.z = 0.7;
  const auto& const_pose = pose;
  const auto& const_twist = twist;
  EXPECT_DOUBLE_EQ(Pose::value(const_pose).position.x, 4.0);
  EXPECT_DOUBLE_EQ(Twist::value(const_twist).angular.z, 0.7);
  if constexpr (WithCovariance) {
    Pose::covariance(pose)[1] = 0.2;
    Twist::covariance(twist)[35] = 0.4;
    EXPECT_DOUBLE_EQ(Pose::covariance(const_pose)[1], 0.2);
    EXPECT_DOUBLE_EQ(Twist::covariance(const_twist)[35], 0.4);
  }
  if constexpr (Stamped) {
    pose.header.frame_id = "map";
    twist.header.stamp.sec = 12;
    EXPECT_EQ(const_pose.header.frame_id, "map");
    EXPECT_EQ(const_twist.header.stamp.sec, 12);
  }
}

TEST(MeasurementSources, MessageVariantsUseTheirActualRosPayloadAndCovariance)
{
  static_assert(std::is_same_v<messages::Pose<false, false>::Message, geometry_msgs::msg::Pose>);
  static_assert(std::is_same_v<messages::Pose<false, true>::Message, geometry_msgs::msg::PoseStamped>);
  static_assert(std::is_same_v<messages::Pose<true, false>::Message, geometry_msgs::msg::PoseWithCovariance>);
  static_assert(std::is_same_v<messages::Pose<true, true>::Message, geometry_msgs::msg::PoseWithCovarianceStamped>);
  static_assert(std::is_same_v<messages::Twist<false, false>::Message, geometry_msgs::msg::Twist>);
  static_assert(std::is_same_v<messages::Twist<false, true>::Message, geometry_msgs::msg::TwistStamped>);
  static_assert(std::is_same_v<messages::Twist<true, false>::Message, geometry_msgs::msg::TwistWithCovariance>);
  static_assert(std::is_same_v<messages::Twist<true, true>::Message, geometry_msgs::msg::TwistWithCovarianceStamped>);
  check_message_access<false, false>();
  check_message_access<false, true>();
  check_message_access<true, false>();
  check_message_access<true, true>();
}

TEST(MeasurementSources, RetainedViewsHoldTheirSlotsUntilReleased)
{
  sources::SourceOptions options;
  options.channel = "pose"; options.topic = "pose"; options.resource = "base";
  options.world = "map"; options.body = "base_link"; options.selection = 3; options.capacity = 2;
  sources::MeasurementQueue queue(options);
  queue.active.store(true);
  sources::MeasurementValues values{};
  sources::MeasurementCovariance covariance = sources::MeasurementCovariance::Identity();
  covariance(0, 1) = covariance(1, 0) = 0.2;
  values[0] = 1.0;
  ASSERT_EQ(queue.push(3, values, covariance, 0), sources::PushResult::accepted);
  auto first = queue.read();
  ASSERT_EQ(std::get<3>(first), contract::CODE_OK);
  EXPECT_DOUBLE_EQ(std::get<1>(first)[1], 0.2);
  values[0] = 2.0;
  ASSERT_EQ(queue.push(3, values, covariance, 1), sources::PushResult::accepted);
  auto second = queue.read();
  values[0] = 3.0;
  EXPECT_EQ(queue.push(3, values, covariance, 2), sources::PushResult::retained_pool_full);
  EXPECT_DOUBLE_EQ(std::get<0>(first)[0], 1.0);
  const rpp::ListConst<double> empty{capnp::List<double>::Reader{}};
  first = {empty, empty, 0, contract::CODE_NOT_READY};
  ASSERT_EQ(queue.push(3, values, covariance, 2), sources::PushResult::accepted);
  auto third = queue.read();
  EXPECT_DOUBLE_EQ(std::get<0>(third)[0], 3.0);
  EXPECT_DOUBLE_EQ(std::get<0>(second)[0], 2.0);
  queue.active.store(false);
  queue.clear();
  EXPECT_EQ(std::get<3>(queue.read()), contract::CODE_NOT_READY);
  EXPECT_DOUBLE_EQ(std::get<0>(third)[0], 3.0);
}

TEST(MeasurementSources, ConfiguredCovarianceUsesEmittedFieldOrder)
{
  sources::SourceOptions options;
  options.channel = "pose";
  options.topic = "pose";
  options.resource = "base";
  options.world = "map";
  options.body = "base_link";
  options.selection = (1u << 0) | (1u << 5);
  EXPECT_THROW(sources::MeasurementQueue(options, {1.0}), std::invalid_argument);
  EXPECT_THROW(sources::MeasurementQueue(options, {1.0, 2.0, 2.0, 1.0}), std::invalid_argument);
  sources::MeasurementQueue queue(options, {2.0, 0.25, 0.25, 3.0});
  queue.active.store(true);
  sources::MeasurementValues values{};
  const sources::MeasurementCovariance sensor_covariance =
    sources::MeasurementCovariance::Identity();
  ASSERT_EQ(queue.push(options.selection, values, sensor_covariance, 0),
    sources::PushResult::accepted);
  const auto [sample, covariance, time, status] = queue.read();
  ASSERT_EQ(status, contract::CODE_OK);
  EXPECT_EQ(sample.size(), 2u);
  EXPECT_EQ(time, 0u);
  ASSERT_EQ(covariance.size(), 4u);
  EXPECT_DOUBLE_EQ(covariance[0], 2.0);
  EXPECT_DOUBLE_EQ(covariance[1], 0.25);
  EXPECT_DOUBLE_EQ(covariance[2], 0.25);
  EXPECT_DOUBLE_EQ(covariance[3], 3.0);
}

TEST(MeasurementSources, RejectionReasonsDistinguishInvalidDataFromUnreadAndRetainedCapacity)
{
  sources::SourceOptions options;
  options.channel = "pose"; options.topic = "pose"; options.resource = "base";
  options.world = "map"; options.body = "base_link"; options.selection = 1; options.capacity = 1;
  sources::MeasurementQueue queue(options);
  sources::MeasurementValues values{};
  sources::MeasurementCovariance covariance = sources::MeasurementCovariance::Identity();
  EXPECT_EQ(queue.push(1, values, covariance, 0), sources::PushResult::skipped);
  queue.active.store(true);
  values[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(queue.push(1, values, covariance, 0), sources::PushResult::invalid_values);
  values[0] = 2.0;
  covariance(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(queue.push(1, values, covariance, 0), sources::PushResult::invalid_covariance);
  covariance(0, 0) = 1.0;
  ASSERT_EQ(queue.push(1, values, covariance, 0), sources::PushResult::accepted);
  EXPECT_EQ(queue.push(1, values, covariance, 1), sources::PushResult::queue_full);
  auto retained = queue.read();
  ASSERT_EQ(std::get<3>(retained), contract::CODE_OK);
  EXPECT_EQ(queue.push(1, values, covariance, 1), sources::PushResult::retained_pool_full);
  EXPECT_DOUBLE_EQ(std::get<0>(retained)[0], 2.0);
  const rpp::ListConst<double> empty{capnp::List<double>::Reader{}};
  retained = {empty, empty, 0, contract::CODE_NOT_READY};
  EXPECT_EQ(queue.push(1, values, covariance, 1), sources::PushResult::accepted);
}

// Expose the selection used by the subscription without involving TF or sensor
// math, so these tests exercise dispatch, ownership, and timestamp acceptance.
class SubscriptionDecoder
{
public:
  using Message = geometry_msgs::msg::PoseStamped;
  static constexpr bool stamped = true;
  SubscriptionDecoder(const sources::SourceOptions& options,
    const std::shared_ptr<rpp_ros2::AdapterRuntime>&) : options_(options) {}
  void reset() {}
  void reset_channel(const std::string&) {}

  template<class Emit>
  void decode(const Message&, const builtin_interfaces::msg::Time& stamp, Emit&& emit)
  {
    sources::MeasurementValues values;
    values.fill(options_.selection);
    values[10] = static_cast<double>(rpp_ros2::ros_helpers::timestamp(stamp).value());
    const sources::MeasurementCovariance covariance = sources::MeasurementCovariance::Identity();
    if (options_.selection & sources::orientation_mask) {
      emit("orientation", options_.selection & sources::orientation_mask, values, covariance);
    }
    if (options_.selection & sources::angular_velocity_mask) {
      emit("angular_velocity", options_.selection & sources::angular_velocity_mask, values, covariance);
    }
  }

private:
  const sources::SourceOptions& options_;
};

class MeasurementSubscriptionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("measurement_dispatch_test", rclcpp::NodeOptions().context(context_));
    ASSERT_EQ(rcl_enable_ros_time_override(node_->get_clock()->get_clock_handle()), RCL_RET_OK);
    set_time(1'000'000'000);
    runtime_ = rpp_ros2::bind_adapter_runtime(*node_, "measurement_dispatch_test");
    options_.channel = "angular_velocity";
    options_.topic = "measurement_dispatch_test";
    options_.resource = "base";
    options_.world = "map";
    options_.body = "base_link";
    options_.selection = sources::orientation_mask | sources::angular_velocity_mask;
    options_.capacity = 8;
    queue_ = std::make_shared<sources::MeasurementQueue>(options_);
    subscription_ = std::make_shared<sources::MeasurementSubscription<SubscriptionDecoder>>(runtime_, options_);
    subscription_->attach(queue_);
    subscription_->start();
    subscription_->activate(queue_);
    publisher_ = node_->create_publisher<SubscriptionDecoder::Message>(options_.topic, 10);
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor_->add_node(node_);
    ASSERT_TRUE(spin_until([&] {return publisher_->get_subscription_count() != 0;}));
  }

  void TearDown() override
  {
    subscription_.reset();
    publisher_.reset();
    queue_.reset();
    executor_.reset();
    runtime_.reset();
    node_.reset();
    if (context_) {context_->shutdown("Measurement dispatch test complete");}
  }

  void set_time(std::uint64_t time)
  {ASSERT_EQ(rcl_set_ros_time_override(node_->get_clock()->get_clock_handle(), time), RCL_RET_OK);}

  template<class Predicate>
  bool spin_until(Predicate ready)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!ready()) {
      if (std::chrono::steady_clock::now() >= deadline) {return false;}
      executor_->spin_once(std::chrono::milliseconds(10));
    }
    return true;
  }

  void publish(std::uint64_t time)
  {
    SubscriptionDecoder::Message message;
    message.header.stamp = rpp_ros2::ros_helpers::timestamp(time).value();
    publisher_->publish(message);
  }

  sources::SourceSample receive(sources::MeasurementQueue& queue)
  {
    auto sample = queue.read();
    EXPECT_TRUE(spin_until([&] {
      if (std::get<3>(sample) == contract::CODE_OK) {return true;}
      sample = queue.read();
      return std::get<3>(sample) == contract::CODE_OK;
    }));
    return sample;
  }

  rclcpp::TimerBase::SharedPtr source_timer()
  {
    return node_->get_node_base_interface()->get_default_callback_group()->find_timer_ptrs_if(
      [](const auto&) {return true;});
  }

  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rpp_ros2::AdapterRuntime> runtime_;
  sources::SourceOptions options_;
  std::shared_ptr<sources::MeasurementQueue> queue_;
  std::shared_ptr<sources::MeasurementSubscription<SubscriptionDecoder>> subscription_;
  rclcpp::Publisher<SubscriptionDecoder::Message>::SharedPtr publisher_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};

TEST_F(MeasurementSubscriptionTest, FutureTimestampsArePreservedForTheConsumerWithoutTimers)
{
  EXPECT_FALSE(source_timer());
  constexpr std::uint64_t now = 1'000'000'000;
  const std::array<std::uint64_t, 3> times{now + 1, now + 50'000, now + 1'000'000'000};
  for (const auto time : times) {publish(time);}
  for (const auto time : times) {
    auto sample = receive(*queue_);
    ASSERT_EQ(std::get<3>(sample), contract::CODE_OK);
    EXPECT_EQ(std::get<2>(sample), time);
    EXPECT_DOUBLE_EQ(std::get<0>(sample)[1], static_cast<double>(time));
  }
  EXPECT_FALSE(source_timer());
}

TEST_F(MeasurementSubscriptionTest, ReadPreservesArrivalOrderAndLeavesTimestampSortingToTheConsumer)
{
  const std::array<std::uint64_t, 3> times{2'000'000'000, 1'500'000'000, 1'000'000'000};
  for (const auto time : times) {publish(time);}
  for (const auto time : times) {
    auto sample = receive(*queue_);
    ASSERT_EQ(std::get<3>(sample), contract::CODE_OK);
    EXPECT_EQ(std::get<2>(sample), time);
  }
  EXPECT_EQ(std::get<3>(queue_->read()), contract::CODE_NOT_READY);
  EXPECT_FALSE(source_timer());
}

TEST_F(MeasurementSubscriptionTest, SharedSubscriptionDecodesOnlyActiveChannels)
{
  auto orientation_options = options_;
  orientation_options.channel = "orientation";
  auto orientation = std::make_shared<sources::MeasurementQueue>(orientation_options);
  subscription_->attach(orientation);
  publish(1'000'000'000);
  auto angular_only = receive(*queue_);
  ASSERT_EQ(std::get<3>(angular_only), contract::CODE_OK);
  EXPECT_DOUBLE_EQ(std::get<0>(angular_only)[0], sources::angular_velocity_mask);
  subscription_->activate(orientation);
  publish(1'000'000'000);
  auto both = receive(*orientation);
  ASSERT_EQ(std::get<3>(both), contract::CODE_OK);
  EXPECT_DOUBLE_EQ(std::get<0>(both)[0], options_.selection);
  subscription_->deactivate(queue_);
  publish(1'000'000'000);
  auto orientation_only = receive(*orientation);
  ASSERT_EQ(std::get<3>(orientation_only), contract::CODE_OK);
  EXPECT_DOUBLE_EQ(std::get<0>(orientation_only)[0], sources::orientation_mask);
  EXPECT_EQ(std::get<3>(queue_->read()), contract::CODE_NOT_READY);
}

TEST_F(MeasurementSubscriptionTest, ClockRewindAcceptsTimeZero)
{
  publish(1'000'000'000);
  auto before = receive(*queue_);
  ASSERT_EQ(std::get<3>(before), contract::CODE_OK);
  set_time(0);
  publish(0);
  auto after = receive(*queue_);
  ASSERT_EQ(std::get<3>(after), contract::CODE_OK);
  EXPECT_EQ(std::get<2>(after), 0);
  EXPECT_FALSE(source_timer());
}

TEST_F(MeasurementSubscriptionTest, DeactivationClearsBufferedSamples)
{
  publish(1'000'000'000);
  ASSERT_TRUE(spin_until([&] {
    std::lock_guard<std::mutex> lock(queue_->mutex);
    return queue_->count != 0;
  }));
  subscription_->deactivate(queue_);
  EXPECT_EQ(std::get<3>(queue_->read()), contract::CODE_NOT_READY);
  subscription_->activate(queue_);
  EXPECT_EQ(std::get<3>(queue_->read()), contract::CODE_NOT_READY);
  EXPECT_FALSE(source_timer());
}

TEST_F(MeasurementSubscriptionTest, TwistFrameConversionPreservesCrossCovariance)
{
  auto options = options_;
  options.selection = sources::twist_mask;
  sources::TwistDecoder<true, true> decoder(options, runtime_);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = options.body;
  transform.child_frame_id = "twist_sensor";
  transform.transform.translation.x = 1.0;
  transform.transform.rotation.z = transform.transform.rotation.w = std::sqrt(0.5);
  ASSERT_TRUE(rpp_ros2::acquire_transform_context(runtime_)->buffer().setTransform(transform, "test", true));
  geometry_msgs::msg::TwistWithCovarianceStamped message;
  message.header.stamp.sec = 1;
  message.header.frame_id = "twist_sensor";
  message.twist.twist.linear.x = 1.0;
  message.twist.twist.linear.y = 2.0;
  message.twist.twist.linear.z = 3.0;
  message.twist.twist.angular.x = 4.0;
  message.twist.twist.angular.y = 5.0;
  message.twist.twist.angular.z = 6.0;
  for (std::size_t axis = 0; axis < 6; ++axis) {message.twist.covariance[axis * 6 + axis] = axis + 1.0;}
  std::size_t emitted = 0;
  decoder.decode(message, message.header.stamp,
    [&](const char*, std::uint16_t, const auto& values, const auto& covariance) {
      ++emitted;
      const std::array<double, 6> expected{-2.0, -5.0, 7.0, -5.0, 4.0, 6.0};
      const std::array<double, 6> variances{2.0, 7.0, 7.0, 5.0, 4.0, 6.0};
      for (std::size_t axis = 0; axis < 6; ++axis) {
        EXPECT_NEAR(values[6 + axis], expected[axis], 1e-12);
        EXPECT_NEAR(covariance(6 + axis, 6 + axis), variances[axis], 1e-12);
      }
      EXPECT_NEAR(covariance(7, 11), -6.0, 1e-12);
      EXPECT_NEAR(covariance(8, 10), 4.0, 1e-12);
    });
  EXPECT_EQ(emitted, 1);
}

TEST_F(MeasurementSubscriptionTest, AccelerationRetainsGravityAndOffsetDependenciesWithoutOtherChannels)
{
  auto options = options_;
  options.selection = sources::acceleration_mask;
  options.imu_world = options.world;
  options.remove_gravity = true;
  sources::ImuDecoder decoder(options, runtime_);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = options.body;
  transform.child_frame_id = "offset_imu";
  transform.transform.translation.x = 1.0;
  transform.transform.rotation.w = 1.0;
  ASSERT_TRUE(rpp_ros2::acquire_transform_context(runtime_)->buffer().setTransform(transform, "test", true));
  sensor_msgs::msg::Imu message;
  message.header.frame_id = "offset_imu";
  message.orientation.w = 1.0;
  message.linear_acceleration.z = 9.80665;
  std::size_t emitted = 0;
  const auto inspect = [&](const char* channel, std::uint16_t available,
      const auto& values, const auto&) {
    EXPECT_STREQ(channel, "linear_acceleration");
    EXPECT_EQ(available, sources::acceleration_mask);
    if (emitted++ == 0) {EXPECT_FALSE(std::isfinite(values[12]));}
    else {
      for (std::size_t axis = 12; axis < 15; ++axis) {EXPECT_NEAR(values[axis], 0.0, 1e-12);}
    }
  };
  message.header.stamp.sec = 1;
  decoder.decode(message, message.header.stamp, inspect);
  message.header.stamp.sec = 2;
  decoder.decode(message, message.header.stamp, inspect);
  EXPECT_EQ(emitted, 2);
}
}  // namespace
