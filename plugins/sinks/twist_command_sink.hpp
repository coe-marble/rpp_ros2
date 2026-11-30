#pragma once

#include "signal_sink_base.hpp"
#include "twist_output.hpp"

namespace rpp_ros2::sinks
{
template<bool Stamped>
class Twist : public detail::SignalSinkBase<detail::TwistOutput<Stamped>> {};
}  // namespace rpp_ros2::sinks
