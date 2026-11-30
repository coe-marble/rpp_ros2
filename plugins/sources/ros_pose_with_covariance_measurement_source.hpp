#pragma once

#include "pose_measurement_source.hpp"

class RosPoseWithCovarianceMeasurementSource final : public rpp_ros2::sources::Pose<true, false> {};
