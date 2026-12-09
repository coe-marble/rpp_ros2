#pragma once

#include "ros_signal_source_base.hpp"
#include "odometry_measurement_decoder.hpp"

class RosOdometryMeasurementSource final
  : public rpp_ros2::sources::RosSignalSourceBase<rpp_ros2::sources::OdometryDecoder> {};
