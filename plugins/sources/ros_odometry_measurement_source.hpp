#pragma once

#include "signal_source_base.hpp"
#include "odometry_measurement_decoder.hpp"

class RosOdometryMeasurementSource final
  : public rpp_ros2::sources::SignalSourceBase<rpp_ros2::sources::OdometryDecoder> {};
