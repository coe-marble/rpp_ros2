#pragma once

#include "measurement_decoder.hpp"
#include <rpp_ros2/message_variants.hpp>

namespace rpp_ros2::sources
{
template<bool WithCovariance, bool Stamped>
class PoseDecoder : public MeasurementDecoder
{
public:
  using Traits = messages::Pose<WithCovariance, Stamped>;
  using Message = typename Traits::Message;
  static constexpr bool stamped = Stamped;
  using MeasurementDecoder::MeasurementDecoder;

  static std::vector<ParameterDescription> parameters()
  {
    auto result = source_parameters("pose", {
      ParameterDescription::create<std::string>("pose_child_frame", ""),
      ParameterDescription::create<bool>("relative", false),
      ParameterDescription::create<bool>("differential", false)});
    if constexpr (!WithCovariance) {
      result.push_back(ParameterDescription::create<std::vector<double>>("covariance", std::vector<double>{}));
    }
    if constexpr (!Stamped) {result.push_back(ParameterDescription::create<std::string>("source_frame", ""));}
    return result;
  }

  static SourceOptions options(const rpp::ComponentContext& context, rclcpp::Node& node)
  {
    auto result = common_options(context, node, pose_mask, {"pose"});
    SourceParameters parameters(context, node);
    pose_options(parameters, result);
    const auto child = parameters.get<std::string>("pose_child_frame");
    if (!child.empty()) {result.pose_child = child;}
    if constexpr (!WithCovariance) {configured_covariance(parameters, result);}
    if constexpr (!Stamped) {
      result.source_frame = parameters.get<std::string>("source_frame");
      if (result.source_frame.empty()) {result.source_frame = result.world;}
    }
    return result;
  }

  void reset() {history_.anchored = history_.previous = false;}
  void reset_channel(const std::string& channel) {if (channel == "pose") {reset();}}

  template<class Emit>
  void decode(const Message& message, const builtin_interfaces::msg::Time& stamp, Emit&& emit)
  {
    const auto& frame = [&]() -> const std::string& {
      if constexpr (Stamped) {return message.header.frame_id;}
      else {return options_.source_frame;}
    }();
    if constexpr (WithCovariance) {
      decode_pose(Traits::value(message), Traits::covariance(message), frame, options_.pose_child, stamp, emit);
    } else {
      decode_pose(Traits::value(message), options_.covariance, frame, options_.pose_child, stamp, emit);
    }
  }

  template<class Emit>
  void decode_pose(const geometry_msgs::msg::Pose& pose, const std::array<double, 36>& input_covariance,
    const std::string& source_frame, const std::string& source_child,
    const builtin_interfaces::msg::Time& stamp, Emit& emit)
  {
    const auto selection = options_.selection & pose_mask;
    if (!selection) {return;}
    const auto frame = transform(options_.world, source_frame, stamp); if (!frame) {return;}
    const auto selected = selection;  // Axes describe the advertised output frame.
    auto values = absent(); MeasurementCovariance covariance = MeasurementCovariance::Zero(); std::array<double, 4> quaternion{};
    const tf2::Vector3 source_position(pose.position.x, pose.position.y, pose.position.z);
    const auto position = source_frame == options_.world ? source_position : *frame * source_position;
    values[0] = position.x(); values[1] = position.y(); values[2] = position.z();
    if (orientation(pose.orientation, values, quaternion) && source_frame != options_.world) {
      const auto q = frame->getRotation() * tf2::Quaternion(quaternion[0], quaternion[1], quaternion[2], quaternion[3]);
      geometry_msgs::msg::Quaternion output; output.x = q.x(); output.y = q.y(); output.z = q.z(); output.w = q.w();
      orientation(output, values, quaternion);
    }
    const auto copy_covariance = [&covariance](const auto& input) {
      for (std::size_t row = 0; row < 6; ++row) {
        for (std::size_t column = 0; column < 6; ++column) {covariance(row, column) = input[row * 6 + column];}
      }
    };
    if (source_frame == options_.world) {copy_covariance(input_covariance);}
    else {copy_covariance(tf2::transformCovariance(input_covariance, *frame));}
    if (source_child != options_.body) {
      const auto child = transform(source_child, options_.body, stamp);
      if (!child || !std::isfinite(values[3])) {return;}
      tf2::Transform body_pose(tf2::Quaternion(quaternion[0], quaternion[1], quaternion[2], quaternion[3]), tf2::Vector3(values[0], values[1], values[2]));
      const auto offset = body_pose.getBasis() * child->getOrigin(); body_pose *= *child;
      values[0] = body_pose.getOrigin().x(); values[1] = body_pose.getOrigin().y(); values[2] = body_pose.getOrigin().z();
      const auto q = body_pose.getRotation(); geometry_msgs::msg::Quaternion q_message;
      q_message.x = q.x(); q_message.y = q.y(); q_message.z = q.z(); q_message.w = q.w(); orientation(q_message, values, quaternion);
      Eigen::Matrix<double, 6, 6> jacobian = Eigen::Matrix<double, 6, 6>::Identity();
      jacobian.topRightCorner<3, 3>() = -skew(Eigen::Vector3d(offset.x(), offset.y(), offset.z()));
      covariance.topLeftCorner<6, 6>() = (jacobian * covariance.topLeftCorner<6, 6>() * jacobian.transpose()).eval();
    }
    if (options_.relative || options_.differential) {
      const auto time = ros_helpers::timestamp(stamp); if (!time) {return;}
      for (std::size_t coordinate = 0; coordinate < 6; ++coordinate) {if (!std::isfinite(values[coordinate])) {return;}}
      auto& history = history_;
      tf2::Transform measured(tf2::Quaternion(quaternion[0], quaternion[1], quaternion[2], quaternion[3]), tf2::Vector3(values[0], values[1], values[2]));
      if (options_.relative) {
        if (!history.anchored) {history.anchor = measured; history.anchored = true;}
        const auto relative = history.anchor.inverse() * measured;
        values[0] = relative.getOrigin().x(); values[1] = relative.getOrigin().y(); values[2] = relative.getOrigin().z();
        const auto q = relative.getRotation(); geometry_msgs::msg::Quaternion q_message;
        q_message.x = q.x(); q_message.y = q.y(); q_message.z = q.z(); q_message.w = q.w(); orientation(q_message, values, quaternion);
        const auto r = rotation(history.anchor.inverse());
        Eigen::Matrix<double, 6, 6> jacobian = Eigen::Matrix<double, 6, 6>::Zero();
        jacobian.topLeftCorner<3, 3>() = r; jacobian.bottomRightCorner<3, 3>() = r;
        covariance.topLeftCorner<6, 6>() = (jacobian * covariance.topLeftCorner<6, 6>() * jacobian.transpose()).eval();
      } else {
        if (history.previous && *time <= history.time) {return;}
        if (!history.previous) {history.pose = measured; history.covariance = covariance.topLeftCorner<6, 6>(); history.time = *time; history.previous = true; return;}
        const double dt = static_cast<double>(*time - history.time) * 1e-9;
        const auto inverse_rotation = measured.getBasis().transpose();
        const auto velocity = inverse_rotation * ((measured.getOrigin() - history.pose.getOrigin()) / dt);
        auto delta = history.pose.getRotation().inverse() * measured.getRotation();
        if (delta.w() < 0.0) {delta = tf2::Quaternion(-delta.x(), -delta.y(), -delta.z(), -delta.w());}
        const double length = std::sqrt(delta.x() * delta.x() + delta.y() * delta.y() + delta.z() * delta.z());
        const double factor = length < 1e-12 ? 2.0 / dt : 2.0 * std::atan2(length, delta.w()) / (length * dt);
        auto differential = absent(); differential[6] = velocity.x(); differential[7] = velocity.y(); differential[8] = velocity.z();
        differential[9] = factor * delta.x(); differential[10] = factor * delta.y(); differential[11] = factor * delta.z();
        MeasurementCovariance output = MeasurementCovariance::Zero();
        Eigen::Matrix<double, 6, 6> jacobian = Eigen::Matrix<double, 6, 6>::Zero();
        const auto r = rotation(measured.inverse()); jacobian.topLeftCorner<3, 3>() = r; jacobian.bottomRightCorner<3, 3>() = r;
        output.block<6, 6>(6, 6) = jacobian * (covariance.topLeftCorner<6, 6>() + history.covariance) * jacobian.transpose() / (dt * dt);
        history.pose = measured; history.covariance = covariance.topLeftCorner<6, 6>(); history.time = *time;
        emit("pose", static_cast<std::uint16_t>(selected << 6), differential, output);
        return;
      }
    }
    emit("pose", selected, values, covariance);

  }

private:
  struct PoseHistory
  {
    bool anchored{false}, previous{false};
    tf2::Transform anchor, pose;
    Eigen::Matrix<double, 6, 6> covariance;
    std::uint64_t time{0};
  };
  PoseHistory history_;
};

}  // namespace rpp_ros2::sources
