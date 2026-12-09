#pragma once

#include "measurement_source_options.hpp"
#include <atomic>
#include <memory>
#include <mutex>
#include <tuple>

namespace rpp_ros2::sources
{
enum class PushResult
{
  accepted,
  skipped,
  invalid_values,
  invalid_covariance,
  queue_full,
  retained_pool_full,
};

struct NumericSample
{
  NumericSample(std::size_t width) : values(width), covariance(width * width) {}
  rpp::List<double> values, covariance;
  std::uint64_t time{0};
  bool queued{false};
};

// One bounded queue per logical source. Returned views pin the entire slot;
// retaining a view reduces capacity instead of allowing its memory to be reused.
struct MeasurementQueue
{
  const std::string channel;
  std::mutex mutex;
  std::atomic<bool> active{false};
  std::uint16_t measured{0}, forced{0};
  rpp_interfaces::FieldLayout layout;
  std::vector<std::size_t> roles, fifo;
  std::vector<std::shared_ptr<NumericSample>> samples;
  std::size_t head{0}, count{0}, next_slot{0};

  explicit MeasurementQueue(
    const SourceOptions & config,
    const std::vector<double> & covariance = {})
  : channel(config.channel)
  {
    measured = config.selection & channel_mask(config.channel);
    if (config.channel == "pose" && config.differential) {measured <<= 6;}
    if (config.topic.empty() || !measured) {return;}
    constexpr std::uint16_t planar = (1u << 2) | (1u << 3) | (1u << 4) | (1u << 8) |
      (1u << 9) | (1u << 10) | (1u << 14);
    forced = config.two_d ? planar : 0;
    static constexpr std::array<const char*, 15> names{
      "x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "vroll", "vpitch", "vyaw", "ax", "ay", "az"};
    std::vector<rpp_interfaces::Field> fields;
    for (std::size_t role = 0; role < 15; ++role) {
      if (!((measured | forced) & (1u << role))) {continue;}
      roles.push_back(role);
      const auto quantity = role < 3 ? rpp_interfaces::contract::QUANTITY_LINEAR_POSITION : role < 6 ? rpp_interfaces::contract::QUANTITY_ANGULAR_POSITION :
        role < 9 ? rpp_interfaces::contract::QUANTITY_LINEAR_VELOCITY : role < 12 ? rpp_interfaces::contract::QUANTITY_ANGULAR_VELOCITY : rpp_interfaces::contract::QUANTITY_LINEAR_ACCELERATION;
      fields.push_back({config.resource + "." + names[role],
        role >= 3 && role < 6 ? rpp_interfaces::contract::COORDINATE_CONTINUOUS_ANGLE : rpp_interfaces::contract::COORDINATE_EUCLIDEAN,
        quantity, 1, role < 6 ? config.world : config.body, config.body, config.resource});
    }
    layout = rpp_interfaces::FieldLayout(std::move(fields));
    if (!covariance.empty()) {prepare_covariance_override(covariance);}
    fifo.resize(config.capacity);
    samples.reserve(config.capacity);
    for (std::size_t slot = 0; slot < config.capacity; ++slot) {
      samples.push_back(std::make_shared<NumericSample>(roles.size()));
    }
  }

  void clear()
  {
    std::lock_guard<std::mutex> lock(mutex);
    for (auto& sample : samples) {sample->queued = false;}
    head = count = next_slot = 0;
  }

  PushResult push(std::uint16_t available, const std::array<double, 15>& values,
    const Eigen::Matrix<double, 15, 15>& covariance, std::uint64_t time)
  {
    if (!active.load(std::memory_order_acquire) || roles.empty()) {return PushResult::skipped;}
    const auto required = measured & ~forced;
    if ((available & required) != required) {return PushResult::skipped;}
    for (const auto role : roles) {
      if (!(forced & (1u << role)) && !std::isfinite(values[role])) {return PushResult::invalid_values;}
    }
    std::lock_guard<std::mutex> lock(mutex);
    if (!active.load(std::memory_order_relaxed)) {return PushResult::skipped;}
    if (count == fifo.size()) {return PushResult::queue_full;}
    auto slot = next_slot;
    for (std::size_t checked = 0; checked < samples.size(); ++checked, slot = (slot + 1) % samples.size()) {
      auto& sample = samples[slot];
      if (sample->queued || sample.use_count() != 1) {continue;}
      for (std::size_t row = 0; row < roles.size(); ++row) {
        sample->values[row] = forced & (1u << roles[row]) ? 0.0 : values[roles[row]];
        for (std::size_t column = 0; column < roles.size(); ++column) {
          const bool constrained = (forced & (1u << roles[row])) || (forced & (1u << roles[column]));
          const auto value = covariance_override_.empty() ? covariance(roles[row], roles[column]) :
            covariance_override_[row * roles.size() + column];
          if (!constrained && !std::isfinite(value)) {return PushResult::invalid_covariance;}
          sample->covariance[row * roles.size() + column] = constrained ? (row == column ? 1e-6 : 0.0) :
            row == column ? ros_helpers::normalize_measurement_variance(value) : value;
        }
      }
      sample->time = time;
      sample->queued = true;
      fifo[(head + count) % fifo.size()] = slot;
      ++count;
      next_slot = (slot + 1) % samples.size();
      return PushResult::accepted;
    }
    return PushResult::retained_pool_full;
  }

  SourceSample read()
  {
    std::unique_lock<std::mutex> lock(mutex, std::try_to_lock);
    const rpp::ListConst<double> empty{capnp::List<double>::Reader{}};
    if (!lock.owns_lock()) {return {empty, empty, 0, rpp_interfaces::contract::CODE_BUDGET_EXCEEDED};}
    if (!active.load(std::memory_order_relaxed) || !count) {return {empty, empty, 0, rpp_interfaces::contract::CODE_NOT_READY};}
    auto sample = samples[fifo[head]];
    sample->queued = false;
    head = (head + 1) % fifo.size();
    --count;
    return {rpp::ListConst<double>(static_cast<capnp::List<double>::Reader>(sample->values), sample),
      rpp::ListConst<double>(static_cast<capnp::List<double>::Reader>(sample->covariance), sample),
      sample->time, rpp_interfaces::contract::CODE_OK};
  }

private:
  void prepare_covariance_override(const std::vector<double> & values)
  {
    const auto width = layout.tangent_size();
    if (values.size() != width && values.size() != width * width) {
      throw std::invalid_argument(
              "measurement_covariance_override must match the source's emitted tangent layout");
    }
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(width, width);
    if (values.size() == width) {
      for (std::size_t index = 0; index < width; ++index) {matrix(index, index) = values[index];}
    } else {
      for (std::size_t row = 0; row < width; ++row) {
        for (std::size_t column = 0; column < width; ++column) {
          matrix(row, column) = values[row * width + column];
        }
      }
    }
    Eigen::LDLT<Eigen::MatrixXd> factor;
    if (!matrix.allFinite() || !matrix.isApprox(matrix.transpose(), 1e-12)) {
      throw std::invalid_argument("measurement_covariance_override must be finite and symmetric");
    }
    factor.compute(matrix);
    if (factor.info() != Eigen::Success || !factor.vectorD().allFinite() ||
      factor.vectorD().minCoeff() < 0.0)
    {
      throw std::invalid_argument("measurement_covariance_override must be positive semidefinite");
    }
    covariance_override_.resize(width * width);
    for (std::size_t row = 0; row < width; ++row) {
      for (std::size_t column = 0; column < width; ++column) {
        covariance_override_[row * width + column] = matrix(row, column);
      }
    }
  }

  std::vector<double> covariance_override_;
};

}  // namespace rpp_ros2::sources
