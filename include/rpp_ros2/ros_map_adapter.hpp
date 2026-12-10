#pragma once

#include <capnp_gen/rpp_interfaces/common/constants.capnp.h>
#include <nav2_msgs/msg/costmap.hpp>
#include <rpp_schema/rpp_interfaces/CostmapSnapshot.hpp>

#include <cmath>
#include <cstdint>
#include <memory>
#include <utility>

namespace rpp_ros2
{

class RppRosMapAdapter
{
public:
  using Message = nav2_msgs::msg::Costmap;
  using Snapshot = rpp_schema::rpp_interfaces::CostmapSnapshot;

  static std::shared_ptr<const Snapshot::Const> read(Message::ConstSharedPtr message)
  {
    const auto & info = message->metadata;
    const auto & origin = info.origin;
    const auto & orientation = origin.orientation;
    // Nav2's raw topic stamps the header and leaves the metadata update time unset.
    const auto & update_time = info.update_time;
    const auto & stamp = update_time.sec == 0 && update_time.nanosec == 0 ?
      message->header.stamp : update_time;
    constexpr double rotation_tolerance = 1e-6;
    if (message->header.frame_id.empty() || !std::isfinite(info.resolution) ||
      info.resolution <= 0 || !std::isfinite(origin.position.x) ||
      !std::isfinite(origin.position.y) ||
      !(std::abs(orientation.x) <= rotation_tolerance &&
      std::abs(orientation.y) <= rotation_tolerance &&
      std::abs(orientation.z) <= rotation_tolerance &&
      std::abs(std::abs(orientation.w) - 1.0) <= rotation_tolerance) ||
      stamp.sec < 0 || stamp.nanosec >= 1000000000U || info.size_x == 0 || info.size_y == 0 ||
      static_cast<std::uint64_t>(info.size_x) * info.size_y != message->data.size())
    {
      return {};
    }
    auto map = std::make_shared<Snapshot>();
    map->features() = schema::rpp_interfaces::COSTMAP_PLANAR;
    auto grid = map->planar();
    grid.frameId() = message->header.frame_id;
    grid.originX() = origin.position.x;
    grid.originY() = origin.position.y;
    grid.resolutionM() = info.resolution;
    grid.width() = info.size_x;
    grid.height() = info.size_y;
    grid.timeNs() = static_cast<std::uint64_t>(stamp.sec) * 1000000000U + stamp.nanosec;
    // Nav2's raw message supplies a timestamp but no observation-health flag.
    grid.currentKnown() = false;

    const capnp::Data::Reader cells(message->data.data(), message->data.size());
    auto borrowed = std::make_unique<rpp::BorrowedDataFields>();
    borrowed->set(
      rpp::DataConst(cells, std::move(message)), Snapshot::Fields::planar,
      rpp_schema::rpp_interfaces::Costmap2D::Fields::cells);
    const auto metadata = static_cast<Snapshot::CapnpType::Reader>(map->as_const());
    return std::make_shared<const Snapshot::Const>(
      Snapshot::Const::construct_with_borrowed(metadata, std::move(map), std::move(borrowed)));
  }
};

}  // namespace rpp_ros2
