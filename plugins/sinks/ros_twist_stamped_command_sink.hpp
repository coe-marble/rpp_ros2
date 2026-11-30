#pragma once

#include "twist_command_sink.hpp"

class RosTwistStampedCommandSink final : public rpp_ros2::sinks::Twist<true> {};
