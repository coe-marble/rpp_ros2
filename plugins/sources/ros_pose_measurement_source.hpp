#pragma once

#include "pose_measurement_source.hpp"

class RosPoseMeasurementSource final : public rpp_ros2::sources::Pose<false, false> {};
