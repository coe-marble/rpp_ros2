#pragma once

#include "wrench_command_sink.hpp"

class RosWrenchStampedCommandSink final : public rpp_ros2::sinks::Wrench<true> {};
