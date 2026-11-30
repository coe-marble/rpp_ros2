#pragma once

#include "pose_measurement_source.hpp"

class RosPoseWithCovarianceStampedMeasurementSource final : public rpp_ros2::sources::Pose<true, true> {};
