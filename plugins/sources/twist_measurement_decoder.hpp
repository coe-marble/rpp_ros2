#pragma once

#include "measurement_decoder.hpp"
#include <rpp_ros2/message_variants.hpp>

namespace rpp_ros2::sources
{
template<bool WithCovariance, bool Stamped>
class TwistDecoder : public MeasurementDecoder
{
public:
  using Traits = messages::Twist<WithCovariance, Stamped>;
  using Message = typename Traits::Message;
  static constexpr bool stamped = Stamped;
  using MeasurementDecoder::MeasurementDecoder;

  static std::vector<ParameterDescription> parameters()
  {
    auto result = source_parameters("twist");
    if constexpr (!WithCovariance) {
      result.push_back(ParameterDescription::create<std::vector<double>>("covariance", std::vector<double>{}));
    }
    if constexpr (!Stamped) {result.push_back(ParameterDescription::create<std::string>("source_frame", ""));}
    return result;
  }

  static SourceOptions options(const rpp::ComponentContext& context, rclcpp::Node& node)
  {
    auto result = common_options(context, node, twist_mask, {"twist"});
    SourceParameters parameters(context, node);
    if constexpr (!WithCovariance) {configured_covariance(parameters, result);}
    if constexpr (!Stamped) {
      result.source_frame = parameters.get<std::string>("source_frame");
      if (result.source_frame.empty()) {result.source_frame = result.body;}
    }
    return result;
  }

  void reset() {}
  void reset_channel(const std::string&) {}

  template<class Emit>
  void decode(const Message& message, const builtin_interfaces::msg::Time& stamp, Emit&& emit)
  {
    const auto& frame = [&]() -> const std::string& {
      if constexpr (Stamped) {return message.header.frame_id;}
      else {return options_.source_frame;}
    }();
    if constexpr (WithCovariance) {
      decode_twist(Traits::value(message), Traits::covariance(message), frame, stamp, emit);
    } else {
      decode_twist(Traits::value(message), options_.covariance, frame, stamp, emit);
    }
  }

  template<class Emit>
  void decode_twist(const geometry_msgs::msg::Twist& twist, const std::array<double, 36>& input_covariance_values,
    const std::string& source_frame, const builtin_interfaces::msg::Time& stamp, Emit& emit)
  {
    const auto selection = options_.selection & twist_mask;
    if (!selection) {return;}
    const auto frame = transform(options_.body, source_frame, stamp); if (!frame) {return;}
    const auto selected = selection;
    auto values = absent(); MeasurementCovariance covariance = MeasurementCovariance::Zero();
    Eigen::Matrix<double, 6, 1> output;
    output << twist.linear.x, twist.linear.y, twist.linear.z,
      twist.angular.x, twist.angular.y, twist.angular.z;
    for (std::size_t row = 0; row < 6; ++row) {
      for (std::size_t column = 0; column < 6; ++column) {covariance(6 + row, 6 + column) = input_covariance_values[row * 6 + column];}
    }
    if (source_frame != options_.body) {
      Eigen::Matrix<double, 6, 6> jacobian = Eigen::Matrix<double, 6, 6>::Zero();
      const auto r = rotation(*frame); const auto t = frame->getOrigin();
      jacobian.topLeftCorner<3, 3>() = r; jacobian.bottomRightCorner<3, 3>() = r;
      jacobian.topRightCorner<3, 3>() = skew(Eigen::Vector3d(t.x(), t.y(), t.z())) * r;
      output = (jacobian * output).eval();
      covariance.block<6, 6>(6, 6) =
        (jacobian * covariance.block<6, 6>(6, 6) * jacobian.transpose()).eval();
    }
    for (std::size_t row = 0; row < 6; ++row) {values[6 + row] = output(row);}
    emit("twist", selected, values, covariance);

  }
};

}  // namespace rpp_ros2::sources
