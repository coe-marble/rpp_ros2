#pragma once

#include "wrench_command_sink.hpp"

class RosWrenchCommandSink final : public rpp_ros2::sinks::Wrench<false> {};
