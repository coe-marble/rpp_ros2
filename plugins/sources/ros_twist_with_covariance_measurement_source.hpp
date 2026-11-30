#pragma once

#include "twist_measurement_source.hpp"

class RosTwistWithCovarianceMeasurementSource final : public rpp_ros2::sources::Twist<true, false> {};
