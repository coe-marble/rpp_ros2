#pragma once

#include "signal_source_base.hpp"
#include "pose_measurement_decoder.hpp"

namespace rpp_ros2::sources
{
template<bool WithCovariance, bool Stamped>
class Pose : public SignalSourceBase<PoseDecoder<WithCovariance, Stamped>> {};
}  // namespace rpp_ros2::sources
