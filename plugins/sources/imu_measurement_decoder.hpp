#pragma once

#include "measurement_decoder.hpp"
#include <sensor_msgs/msg/imu.hpp>

namespace rpp_ros2::sources
{
class ImuDecoder : public MeasurementDecoder
{
public:
  using Message = sensor_msgs::msg::Imu;
  static constexpr bool stamped = true;
  using MeasurementDecoder::MeasurementDecoder;

  static std::vector<ParameterDescription> parameters()
  {
    return source_parameters("angular_velocity", {
      ParameterDescription::create<std::string>("imu_world_frame", ""),
      ParameterDescription::create<double>("unknown_covariance_variance", 1e-9),
      ParameterDescription::create<bool>("remove_gravity", false)});
  }

  static SourceOptions options(const rpp::ComponentContext& context, rclcpp::Node& node)
  {
    auto result = common_options(context, node, orientation_mask | angular_velocity_mask | acceleration_mask,
      {"orientation", "angular_velocity", "linear_acceleration"});
    SourceParameters parameters(context, node);
    result.remove_gravity = parameters.get<bool>("remove_gravity");
    result.unknown_covariance_variance = parameters.get<double>("unknown_covariance_variance");
    const auto world = parameters.get<std::string>("imu_world_frame");
    if (!world.empty()) {result.imu_world = world;}
    if (!std::isfinite(result.unknown_covariance_variance) || result.unknown_covariance_variance < 0) {
      throw std::invalid_argument("Unknown IMU covariance variance must be finite and nonnegative");
    }
    return result;
  }

  void reset() {previous_gyro_time_.reset();}
  void reset_channel(const std::string&) {}

  template<class Emit>
  void decode(const Message& message, const builtin_interfaces::msg::Time& stamp, Emit&& emit)
  {
    if (!options_.selection) {return;}
    const auto frame = transform(options_.body, message.header.frame_id, stamp); if (!frame) {return;}
    const auto selected = options_.selection;
    const bool use_orientation = selected & orientation_mask;
    const bool use_angular = selected & angular_velocity_mask;
    const bool use_acceleration = selected & acceleration_mask;
    const auto t = frame->getOrigin();
    const Eigen::Vector3d offset(t.x(), t.y(), t.z());
    const bool move_acceleration = use_acceleration && offset.squaredNorm() > 1e-18;
    // Acceleration may need orientation for gravity and angular velocity for
    // an off-center sensor, even when those channels are not fused themselves.
    const bool need_orientation = use_orientation || (use_acceleration && options_.remove_gravity);
    const bool need_angular = use_angular || move_acceleration;
    auto values = absent(); MeasurementCovariance covariance = MeasurementCovariance::Zero(); std::array<double, 4> quaternion{};
    const auto load_covariance = [&](const auto& input, Eigen::Matrix3d& output) {
      output.setZero();
      if (input[0] < 0) {return false;}
      const bool unknown = std::all_of(input.begin(), input.end(), [](double value) {return value == 0.0;});
      if (unknown && options_.unknown_covariance_variance == 0) {return false;}
      for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
          output(row, column) = unknown ? (row == column ? options_.unknown_covariance_variance : 0.0) : input[row * 3 + column];
        }
      }
      return output.allFinite();
    };
    Eigen::Matrix3d angular_covariance, acceleration_covariance, orientation_covariance;
    const bool angular_available = need_angular && load_covariance(message.angular_velocity_covariance, angular_covariance);
    const bool acceleration_available = use_acceleration && load_covariance(message.linear_acceleration_covariance, acceleration_covariance);
    const bool orientation_available = need_orientation && load_covariance(message.orientation_covariance, orientation_covariance);
    bool valid_orientation = orientation_available && orientation(message.orientation, values, quaternion);
    if (valid_orientation && (options_.world != options_.imu_world || message.header.frame_id != options_.body)) {
      const auto world = transform(options_.world, options_.imu_world, stamp);
      if (!world) {valid_orientation = false;}
      else {
        const auto q = world->getRotation() * tf2::Quaternion(quaternion[0], quaternion[1], quaternion[2], quaternion[3]) * frame->getRotation().inverse();
        geometry_msgs::msg::Quaternion output; output.x = q.x(); output.y = q.y(); output.z = q.z(); output.w = q.w();
        valid_orientation = orientation(output, values, quaternion);
      }
    }
    const auto r = rotation(*frame);
    Eigen::Vector3d omega = Eigen::Vector3d::Zero();
    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
    if (angular_available) {
      omega = Eigen::Vector3d(message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z);
      if (message.header.frame_id != options_.body) {omega = (r * omega).eval();}
    }
    if (acceleration_available) {
      acceleration = Eigen::Vector3d(message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z);
      if (message.header.frame_id != options_.body) {acceleration = (r * acceleration).eval();}
    }
    if (message.header.frame_id != options_.body) {
      if (angular_available) {angular_covariance = (r * angular_covariance * r.transpose()).eval();}
      if (acceleration_available) {acceleration_covariance = (r * acceleration_covariance * r.transpose()).eval();}
      if (orientation_available) {orientation_covariance = (r * orientation_covariance * r.transpose()).eval();}
    }
    const auto time = ros_helpers::timestamp(stamp);
    if (acceleration_available && move_acceleration) {
      if (time && previous_gyro_time_ && *time > *previous_gyro_time_ && omega.allFinite() && angular_available) {
        const double dt = static_cast<double>(*time - *previous_gyro_time_) * 1e-9;
        const Eigen::Vector3d previous(previous_gyro_[0], previous_gyro_[1], previous_gyro_[2]);
        const Eigen::Vector3d alpha = (omega - previous) / dt;
        acceleration -= skew(alpha) * offset + skew(omega) * (skew(omega) * offset);
        const Eigen::Matrix3d centripetal = omega.dot(offset) * Eigen::Matrix3d::Identity() + omega * offset.transpose() - 2.0 * offset * omega.transpose();
        const Eigen::Matrix3d current_jacobian = skew(offset) / dt - centripetal;
        const Eigen::Matrix3d previous_jacobian = -skew(offset) / dt;
        acceleration_covariance += current_jacobian * angular_covariance * current_jacobian.transpose() +
          previous_jacobian * previous_gyro_covariance_ * previous_jacobian.transpose();
      } else {
        // Angular acceleration is required to move an off-center accelerometer.
        // Establish its derivative history before fusing that acceleration.
        acceleration.setConstant(std::numeric_limits<double>::quiet_NaN());
      }
    }
    if (move_acceleration && angular_available && time &&
      (!previous_gyro_time_ || *time > *previous_gyro_time_) && omega.allFinite()) {
      previous_gyro_ = {omega.x(), omega.y(), omega.z()}; previous_gyro_time_ = *time; previous_gyro_covariance_ = angular_covariance;
    }
    if (acceleration_available && options_.remove_gravity) {
      if (!valid_orientation) {acceleration.setConstant(std::numeric_limits<double>::quiet_NaN());}
      else {
        const auto gravity = tf2::quatRotate(tf2::Quaternion(quaternion[0], quaternion[1], quaternion[2], quaternion[3]).inverse(), tf2::Vector3(0, 0, 9.80665));
        acceleration -= Eigen::Vector3d(gravity.x(), gravity.y(), gravity.z());
      }
    }
    if (orientation_available) {covariance.block<3, 3>(3, 3) = orientation_covariance;}
    if (angular_available) {
      for (std::size_t axis = 0; axis < 3; ++axis) {values[9 + axis] = omega(axis);}
      covariance.block<3, 3>(9, 9) = angular_covariance;
    }
    if (acceleration_available) {
      for (std::size_t axis = 0; axis < 3; ++axis) {values[12 + axis] = acceleration(axis);}
      covariance.block<3, 3>(12, 12) = acceleration_covariance;
    }
    if (valid_orientation && use_orientation) {
      emit("orientation", selected & orientation_mask, values, covariance);
    }
    if (angular_available && use_angular) {
      emit("angular_velocity", selected & angular_velocity_mask, values, covariance);
    }
    if (acceleration_available && use_acceleration) {
      emit("linear_acceleration", selected & acceleration_mask, values, covariance);
    }

  }

private:
  std::array<double, 3> previous_gyro_{};
  Eigen::Matrix3d previous_gyro_covariance_{Eigen::Matrix3d::Zero()};
  std::optional<std::uint64_t> previous_gyro_time_;
};
}  // namespace rpp_ros2::sources
