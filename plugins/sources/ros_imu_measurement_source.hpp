#pragma once

#include "ros_signal_source_base.hpp"
#include "imu_measurement_decoder.hpp"

class RosImuMeasurementSource final
  : public rpp_ros2::sources::RosSignalSourceBase<rpp_ros2::sources::ImuDecoder> {};
