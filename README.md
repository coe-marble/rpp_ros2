# rpp_ros2

ROS 2 lifecycle helpers and concrete transport plugins for RPP.

The plugin interfaces stay in `rpp_interfaces`. These implementations own the ROS
subscriptions, publishers, conversion and bounded buffering:

| Plugin | ROS message | Portable interface |
| --- | --- | --- |
| `RosImuMeasurementSource` | `sensor_msgs/msg/Imu` | `SignalSource` |
| `RosOdometryMeasurementSource` | `nav_msgs/msg/Odometry` | `SignalSource` |
| `RosPoseMeasurementSource` | `geometry_msgs/msg/Pose` | `SignalSource` |
| `RosPoseStampedMeasurementSource` | `geometry_msgs/msg/PoseStamped` | `SignalSource` |
| `RosPoseWithCovarianceMeasurementSource` | `geometry_msgs/msg/PoseWithCovariance` | `SignalSource` |
| `RosPoseWithCovarianceStampedMeasurementSource` | `geometry_msgs/msg/PoseWithCovarianceStamped` | `SignalSource` |
| `RosTwistMeasurementSource` | `geometry_msgs/msg/Twist` | `SignalSource` |
| `RosTwistStampedMeasurementSource` | `geometry_msgs/msg/TwistStamped` | `SignalSource` |
| `RosTwistWithCovarianceMeasurementSource` | `geometry_msgs/msg/TwistWithCovariance` | `SignalSource` |
| `RosTwistWithCovarianceStampedMeasurementSource` | `geometry_msgs/msg/TwistWithCovarianceStamped` | `SignalSource` |
| `RosTwistCommandSink` | `geometry_msgs/msg/Twist` | `SignalSink` |
| `RosTwistStampedCommandSink` | `geometry_msgs/msg/TwistStamped` | `SignalSink` |
| `RosWrenchCommandSink` | `geometry_msgs/msg/Wrench` | `SignalSink` |
| `RosWrenchStampedCommandSink` | `geometry_msgs/msg/WrenchStamped` | `SignalSink` |

An application can bind its existing node before configuring plugins:

```cpp
auto ros = rpp_ros2::bind_adapter_runtime(node, "default");
// Keep ros and node alive until the application closes its components.
```

A plugin acquires that process-local group through
`acquire_adapter_runtime("sensor_adapters", options, "default")`.
If the host already bound the group, the plugin uses the host's node and executor.
Otherwise the first acquisition creates the named node with the supplied
`rclcpp::NodeOptions` (which default normally) and an executor thread. An
uninitialized default context is replaced with a private context. Only an owned
context is shut down on release. The registry lives in a small shared library;
the lifecycle helpers remain header-only. Nothing is passed through Cap'n Proto.
Different processes have their own runtimes. Use different groups for independent
hosts in the same process; the first acquisition fixes a group's node/options.

Every measurement source has `channel`. Pose sources use `pose`, twist sources
use `twist`, odometry supports both, and IMU supports `orientation`,
`angular_velocity` and `linear_acceleration`. Configure separate components for
the channels you need. Sources also declare topic, resource and frame metadata.
Matching channels share one subscription and decoder. Fifteen `axes` flags select
coordinates in navigation order: position, Euler angles, linear velocity, angular
velocity, acceleration, each x/y/z, in the advertised output frames after ROS
frame conversion. Selected coordinates must all be available;
missing channels are skipped. `unknown_covariance_variance` resolves an IMU's
unspecified all-zero covariance (default 1e-9); zero rejects that channel instead.
`queue_size` bounds unread and retained samples. Native `read()` does no ROS work,
allocation or blocking; returned views keep their sample slot immutable.
Sources preserve acquisition timestamps, including future ones. The consumer
queues those samples until its regular update reaches their timestamp; sources
do not create polling or retry timers.

Pose and Twist use the C++ templates `sources::Pose<WithCovariance, Stamped>` and
`sources::Twist<WithCovariance, Stamped>`. Their callbacks and payload access are
selected with `if constexpr`. IMU and odometry use their fixed ROS message types.
Every registered plugin has its own `ros_*.hpp` file containing one concrete
class. Conversion lives in the corresponding `*_measurement_decoder.hpp`;
the family templates live in `pose_measurement_source.hpp` and
`twist_measurement_source.hpp`. `measurement_subscription.hpp` owns the typed
subscription and pending messages, and `measurement_queue.hpp` owns numeric
storage. Sinks likewise keep concrete plugins, template families, and output
conversion in separate files.

Parameters follow the selected message type. Gravity removal and unknown
covariance handling belong to IMU; relative/differential settings belong to pose
and odometry. A message without covariance requires `covariance`: six diagonal
values or a 36-value row-major matrix. An unstamped message uses reception time
and `source_frame` (defaulting to the world frame for pose and body frame for
twist). Stamped messages use their header. `world_frame` also identifies the
synthetic pose constraints when `two_d_mode` is enabled.

Sources use their configured frame names directly, including in their advertised
layouts. Resolve vehicle namespaces in launch and pass complete `world_frame`,
`body_frame` and other message-specific frame parameters. The estimator model
and observation layouts must use those same frames.

Sinks require `topic` and `resource`; `frame` defaults to `base_link`.
With `dimensions=2`, their layout is linear x/y followed by angular z; 3D uses
linear x/y/z followed by angular x/y/z. Twist fields describe velocity; wrench
fields describe force and torque. `write()` copies into a prepared queue and
returns acceptance, not delivery. It never publishes or reads the ROS clock.
The executor checks time again before publishing. Commands expire after
`timeout_sec` (default 0.5); `stop_on_timeout=true` sends one zero command after
expiry, and requests a zero command on deactivation. Cleanup discards pending
commands. Delivery is not acknowledged and requires a running executor.
Stamped sinks set their header from the command's timestamp and configured frame.
Twist and Wrench sinks select stamped/plain messages through their `Stamped`
template argument; neither carries command covariance.

Documentation is maintained in `rpp_docs`:

- [ROS 2 integration](../../rpp_docs/docs/ros2-integration.md).
- [Managed runtimes and lifecycle](../../rpp_docs/docs/runtime-lifecycle.md).

[Read the guide on GitHub](https://github.com/coe-marble/rpp_docs/blob/develop/docs/ros2-integration.md).
