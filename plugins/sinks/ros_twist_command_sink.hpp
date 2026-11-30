#pragma once

#include "twist_command_sink.hpp"

class RosTwistCommandSink final : public rpp_ros2::sinks::Twist<false> {};
