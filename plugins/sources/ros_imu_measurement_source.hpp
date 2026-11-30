#pragma once

#include "signal_source_base.hpp"
#include "imu_measurement_decoder.hpp"

class RosImuMeasurementSource final
  : public rpp_ros2::sources::SignalSourceBase<rpp_ros2::sources::ImuDecoder> {};
