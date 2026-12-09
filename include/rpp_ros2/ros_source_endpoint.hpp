#pragma once

#include <string>

namespace rpp_ros2
{
// Optional inspection API for native ROS sources. SignalSource continues to
// provide only its numeric contract and samples.
class RosSourceEndpoint
{
public:
  virtual ~RosSourceEndpoint() = default;
  virtual std::string source_topic() const = 0;
  virtual std::string source_topic_type() const = 0;
};
}  // namespace rpp_ros2
