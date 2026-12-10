#pragma once

#include <capnp_gen/rpp_interfaces/common/constants.capnp.h>
#include <rpp_cpp/plugin.hpp>
#include <rpp_plugin_types/rpp_interfaces/CostmapReader.hpp>
#include <rpp_ros2/adapter_runtime.hpp>
#include <rpp_ros2/ros_map_adapter.hpp>

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <tuple>
#include <utility>

class RosCostmapReader final : public rpp_interfaces::CostmapReader
{
  using Message = rpp_ros2::RppRosMapAdapter::Message;
  using Snapshot = CostmapSnapshot::Const;
  using WireSnapshot = schema::rpp_interfaces::CostmapSnapshot;

  struct Cache
  {
    std::mutex mutex;
    std::shared_ptr<const Snapshot> snapshot;
    std::uint64_t generation = 0;
  };

public:
  using ParameterDescription = rpp::params::ParameterDescription;
  RPP_PARAMETERS(
    ParameterDescription::create<std::string>("topic", "local_costmap/costmap_raw"),
    ParameterDescription::create<std::string>("runtime_node_name", "rpp_costmap_reader"),
    ParameterDescription::create<std::string>("runtime_group", "costmap")
  )

  rpp::CallbackResult on_configure(const rpp::ComponentContext & context) override
  {
    auto topic = context.get_parameter<std::string>("topic");
    if (topic.empty()) {return rpp::CallbackResult::failure("Costmap topic must be nonempty");}
    const auto & parameters = context.get_parameter_context();
    if (topic.front() != '/' && parameters.contains("namespace")) {
      auto prefix = parameters.get<std::string>("namespace");
      if (!prefix.empty()) {
        if (prefix.front() != '/') {prefix.insert(0, "/");}
        if (prefix.back() != '/') {prefix += '/';}
        topic = prefix + topic;
      }
    }
    runtime_ = rpp_ros2::acquire_adapter_runtime(
      context.get_parameter<std::string>("runtime_node_name"),
      rclcpp::NodeOptions{}, context.get_parameter<std::string>("runtime_group"));
    topic_ = std::move(topic);
    return {};
  }

  rpp::CallbackResult on_activate() override
  {
    if (!runtime_) {return rpp::CallbackResult::failure("Configure the costmap reader first");}
    std::uint64_t generation;
    {
      std::lock_guard lock(cache_->mutex);
      generation = ++cache_->generation;
    }
    subscription_ = runtime_->node().create_subscription<Message>(
      topic_, rclcpp::QoS(1).reliable().transient_local(),
      [cache = cache_, generation](Message::ConstSharedPtr message) {
        auto snapshot = rpp_ros2::RppRosMapAdapter::read(std::move(message));
        if (!snapshot) {return;}
        std::lock_guard lock(cache->mutex);
        if (cache->generation == generation) {cache->snapshot = std::move(snapshot);}
      });
    return {};
  }

  rpp::CallbackResult on_deactivate() override
  {
    {
      std::lock_guard lock(cache_->mutex);
      ++cache_->generation;
      cache_->snapshot.reset();
    }
    subscription_.reset();
    return {};
  }

  rpp::CallbackResult on_cleanup() override
  {
    on_deactivate();
    runtime_.reset();
    return {};
  }

  CostmapReaderDesc::Const getDesc() override
  {
    CostmapReaderDesc description;
    description.features() = schema::rpp_interfaces::COSTMAP_PLANAR;
    return CostmapReaderDesc::Const(std::move(description));
  }

  std::tuple<Snapshot, std::uint8_t> getMap() override
  {
    std::shared_ptr<const Snapshot> snapshot;
    {
      // Publication builds a complete message before taking this lock.
      // Readers on a control tick can retry without waiting for publication.
      std::unique_lock lock(cache_->mutex, std::try_to_lock);
      if (lock.owns_lock()) {snapshot = cache_->snapshot;}
    }
    if (!snapshot) {
      return {Snapshot(WireSnapshot::Reader{}), schema::rpp_interfaces::CODE_NOT_READY};
    }
    return {snapshot->shallow_copy(), schema::rpp_interfaces::CODE_OK};
  }

private:
  std::shared_ptr<Cache> cache_ = std::make_shared<Cache>();
  std::shared_ptr<rpp_ros2::AdapterRuntime> runtime_;
  rclcpp::Subscription<Message>::SharedPtr subscription_;
  std::string topic_;
};
