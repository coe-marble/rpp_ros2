#pragma once

#include "twist_measurement_source.hpp"

class RosTwistMeasurementSource final : public rpp_ros2::sources::Twist<false, false> {};
