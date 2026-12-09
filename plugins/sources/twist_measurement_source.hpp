#pragma once

#include "ros_signal_source_base.hpp"
#include "twist_measurement_decoder.hpp"

namespace rpp_ros2::sources
{
template<bool WithCovariance, bool Stamped>
class Twist : public RosSignalSourceBase<TwistDecoder<WithCovariance, Stamped>> {};
}  // namespace rpp_ros2::sources
