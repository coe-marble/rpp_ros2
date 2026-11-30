#pragma once

#include <rpp_interfaces/field_layout.hpp>
#include <rpp_ros2/message_variants.hpp>
#include <vector>

namespace rpp_ros2::detail
{
template<bool Stamped>
struct WrenchOutput
{
  using Traits = messages::Wrench<Stamped>;
  using Message = typename Traits::Message;
  static constexpr bool stamped = Stamped;
  static rpp_interfaces::FieldLayout layout(const std::string& resource, const std::string& frame, std::size_t dimensions)
  {
    namespace c = rpp_interfaces::contract;
    return rpp_interfaces::FieldLayout({
      {resource + ".cmdForce", c::COORDINATE_EUCLIDEAN, c::QUANTITY_FORCE,
        static_cast<std::uint32_t>(dimensions), frame, frame, resource},
      {resource + ".cmdMoment", c::COORDINATE_EUCLIDEAN, c::QUANTITY_MOMENT,
        dimensions == 2 ? 1u : 3u, frame, frame, resource}});
  }
  static void assign(const std::vector<double>& values, std::size_t dimensions, Message& message)
  {
    auto& value = Traits::value(message);
    value.force.x = values[0]; value.force.y = values[1];
    value.force.z = dimensions == 2 ? 0.0 : values[2];
    value.torque.x = dimensions == 2 ? 0.0 : values[3];
    value.torque.y = dimensions == 2 ? 0.0 : values[4];
    value.torque.z = dimensions == 2 ? values[2] : values[5];
  }
};
}  // namespace rpp_ros2::detail
