#include "ul_bcp_bridge/gimbal_angle_adapter.hpp"

#include <cmath>

namespace ul_bcp
{
namespace
{

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kRangeTolerance = 1.0e-9;

bool sign_is_valid(double sign) noexcept
{
  return sign == 1.0 || sign == -1.0;
}

bool finite_positive(double value) noexcept
{
  return std::isfinite(value) && value > 0.0;
}

bool mode_is_valid(VisionMode mode) noexcept
{
  return mode == VisionMode::kIdle || mode == VisionMode::kAim ||
         mode == VisionMode::kAimAndRequestFire;
}

}  // namespace

GimbalAngleAdapter::GimbalAngleAdapter(GimbalAdapterConfig config)
: config_(config)
{
  valid_configuration_ =
    sign_is_valid(config_.yaw_sign) && sign_is_valid(config_.pitch_sign) &&
    std::isfinite(config_.yaw_zero_offset_rad) &&
    std::isfinite(config_.pitch_zero_offset_rad) &&
    finite_positive(config_.max_abs_pitch_rad) &&
    finite_positive(config_.max_abs_yaw_velocity_rad_s) &&
    finite_positive(config_.max_abs_yaw_acceleration_rad_s2) &&
    std::isfinite(config_.max_yaw_jump_margin_rad) &&
    config_.max_yaw_jump_margin_rad >= 0.0 &&
    finite_positive(config_.continuity_check_max_gap_s);
}

bool GimbalAngleAdapter::valid_configuration() const noexcept
{
  return valid_configuration_;
}

const GimbalAdapterConfig & GimbalAngleAdapter::config() const noexcept
{
  return config_;
}

GimbalAdapterResult<VisionCommand> GimbalAngleAdapter::command_to_protocol(
  const LogicalGimbalCommand & command) const
{
  if (!valid_configuration_) {
    return {std::nullopt, GimbalAdapterError::kInvalidConfiguration};
  }
  if (!mode_is_valid(command.mode)) {
    return {std::nullopt, GimbalAdapterError::kInvalidMode};
  }
  if (!std::isfinite(command.yaw) || !std::isfinite(command.yaw_velocity) ||
    !std::isfinite(command.yaw_acceleration) || !std::isfinite(command.pitch))
  {
    return {std::nullopt, GimbalAdapterError::kNonFinite};
  }
  if (std::abs(command.pitch) > config_.max_abs_pitch_rad + kRangeTolerance) {
    return {std::nullopt, GimbalAdapterError::kPitchOutOfRange};
  }
  if (std::abs(command.yaw_velocity) >
    config_.max_abs_yaw_velocity_rad_s + kRangeTolerance)
  {
    return {std::nullopt, GimbalAdapterError::kYawVelocityOutOfRange};
  }
  if (std::abs(command.yaw_acceleration) >
    config_.max_abs_yaw_acceleration_rad_s2 + kRangeTolerance)
  {
    return {std::nullopt, GimbalAdapterError::kYawAccelerationOutOfRange};
  }

  VisionCommand raw;
  raw.mode = command.mode;
  raw.spin_target = command.spin_target;
  raw.yaw_mdeg = Codec::radians_to_millidegrees(
    config_.yaw_sign * command.yaw + config_.yaw_zero_offset_rad);
  raw.yaw_velocity_mdeg_s = Codec::radians_to_millidegrees(
    config_.yaw_sign * command.yaw_velocity);
  raw.yaw_acceleration_mdeg_s2 = Codec::radians_to_millidegrees(
    config_.yaw_sign * command.yaw_acceleration);
  raw.pitch_mdeg = Codec::radians_to_millidegrees(
    config_.pitch_sign * command.pitch + config_.pitch_zero_offset_rad);
  return {raw, GimbalAdapterError::kNone};
}

GimbalAdapterResult<LogicalGimbalFeedback> GimbalAngleAdapter::feedback_from_protocol(
  const GimbalFeedback & feedback,
  const std::optional<LogicalGimbalFeedback> & previous,
  double elapsed_seconds) const
{
  if (!valid_configuration_) {
    return {std::nullopt, GimbalAdapterError::kInvalidConfiguration};
  }
  if (feedback.gimbal_mode > 3U) {
    return {std::nullopt, GimbalAdapterError::kInvalidMode};
  }

  LogicalGimbalFeedback logical;
  logical.gimbal_mode = feedback.gimbal_mode;
  logical.yaw = config_.yaw_sign *
    (Codec::millidegrees_to_radians(feedback.yaw_mdeg) - config_.yaw_zero_offset_rad);
  logical.pitch = config_.pitch_sign *
    (Codec::millidegrees_to_radians(feedback.pitch_mdeg) - config_.pitch_zero_offset_rad);
  logical.yaw_velocity = config_.yaw_sign *
    Codec::millidegrees_to_radians(feedback.yaw_velocity_mdeg_s);
  logical.yaw_acceleration = config_.yaw_sign *
    Codec::millidegrees_to_radians(feedback.yaw_acceleration_mdeg_s2);

  if (!std::isfinite(logical.yaw) || !std::isfinite(logical.pitch) ||
    !std::isfinite(logical.yaw_velocity) || !std::isfinite(logical.yaw_acceleration))
  {
    return {std::nullopt, GimbalAdapterError::kNonFinite};
  }
  if (std::abs(logical.pitch) > config_.max_abs_pitch_rad + kRangeTolerance) {
    return {std::nullopt, GimbalAdapterError::kPitchOutOfRange};
  }
  if (std::abs(logical.yaw_velocity) >
    config_.max_abs_yaw_velocity_rad_s + kRangeTolerance)
  {
    return {std::nullopt, GimbalAdapterError::kYawVelocityOutOfRange};
  }
  if (std::abs(logical.yaw_acceleration) >
    config_.max_abs_yaw_acceleration_rad_s2 + kRangeTolerance)
  {
    return {std::nullopt, GimbalAdapterError::kYawAccelerationOutOfRange};
  }
  if (previous && std::isfinite(elapsed_seconds) && elapsed_seconds > 0.0 &&
    elapsed_seconds <= config_.continuity_check_max_gap_s)
  {
    const double allowed_step =
      config_.max_abs_yaw_velocity_rad_s * elapsed_seconds +
      config_.max_yaw_jump_margin_rad;
    if (std::abs(logical.yaw - previous->yaw) > allowed_step) {
      return {std::nullopt, GimbalAdapterError::kYawDiscontinuity};
    }
  }
  return {logical, GimbalAdapterError::kNone};
}

std::optional<double> GimbalAngleAdapter::nearest_equivalent_angle(
  double wrapped_target, double current_continuous_yaw) noexcept
{
  if (!std::isfinite(wrapped_target) || !std::isfinite(current_continuous_yaw)) {
    return std::nullopt;
  }
  return current_continuous_yaw + std::remainder(
    wrapped_target - current_continuous_yaw, kTwoPi);
}

}  // namespace ul_bcp
