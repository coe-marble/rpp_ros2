#pragma once

#include "twist_measurement_source.hpp"

class RosTwistWithCovarianceStampedMeasurementSource final : public rpp_ros2::sources::Twist<true, true> {};
