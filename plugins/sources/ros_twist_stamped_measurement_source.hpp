#pragma once

#include "twist_measurement_source.hpp"

class RosTwistStampedMeasurementSource final : public rpp_ros2::sources::Twist<false, true> {};
