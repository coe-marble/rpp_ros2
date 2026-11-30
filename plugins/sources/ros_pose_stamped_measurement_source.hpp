#pragma once

#include "pose_measurement_source.hpp"

class RosPoseStampedMeasurementSource final : public rpp_ros2::sources::Pose<false, true> {};
