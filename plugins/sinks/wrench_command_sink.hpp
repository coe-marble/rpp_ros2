#pragma once

#include "signal_sink_base.hpp"
#include "wrench_output.hpp"

namespace rpp_ros2::sinks
{
template<bool Stamped>
class Wrench : public detail::SignalSinkBase<detail::WrenchOutput<Stamped>> {};
}  // namespace rpp_ros2::sinks
