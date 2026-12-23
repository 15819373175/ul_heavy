#ifndef UL_BCP_BRIDGE__GIMBAL_ANGLE_ADAPTER_HPP_
#define UL_BCP_BRIDGE__GIMBAL_ANGLE_ADAPTER_HPP_

#include <cstddef>
#include <optional>

#include "ul_bcp_bridge/bcp_codec.hpp"

namespace ul_bcp
{

struct GimbalAdapterConfig
{
  double yaw_sign{1.0};
  double pitch_sign{-1.0};
  double yaw_zero_offset_rad{0.0};
  double pitch_zero_offset_rad{0.0};
  double max_abs_pitch_rad{1.0471975511965976};       // 60 degrees
  double max_abs_yaw_velocity_rad_s{12.566370614359172};  // 720 degrees/s
  double max_abs_yaw_acceleration_rad_s2{349.0658503988659};  // 20000 degrees/s^2
  double max_yaw_jump_margin_rad{0.08726646259971647};  // 5 degrees
  double continuity_check_max_gap_s{0.2};
};

struct LogicalGimbalCommand
{
  VisionMode mode{VisionMode::kIdle};
  double yaw{0.0};
  double yaw_velocity{0.0};
  double yaw_acceleration{0.0};
  double pitch{0.0};
  bool spin_target{false};
};

struct LogicalGimbalFeedback
{
  std::uint8_t gimbal_mode{0};
  double yaw{0.0};
  double pitch{0.0};
  double yaw_velocity{0.0};
  double yaw_acceleration{0.0};
};

enum class GimbalAdapterError
{
  kNone,
  kInvalidConfiguration,
  kNonFinite,
  kInvalidMode,
  kPitchOutOfRange,
  kYawVelocityOutOfRange,
  kYawAccelerationOutOfRange,
  kYawDiscontinuity,
};

template<typename T>
struct GimbalAdapterResult
{
  std::optional<T> value;
  GimbalAdapterError error{GimbalAdapterError::kNone};
};

class GimbalAngleAdapter
{
public:
  explicit GimbalAngleAdapter(GimbalAdapterConfig config = {});

  bool valid_configuration() const noexcept;
  const GimbalAdapterConfig & config() const noexcept;

  GimbalAdapterResult<VisionCommand> command_to_protocol(
    const LogicalGimbalCommand & command) const;

  GimbalAdapterResult<LogicalGimbalFeedback> feedback_from_protocol(
    const GimbalFeedback & feedback,
    const std::optional<LogicalGimbalFeedback> & previous = std::nullopt,
    double elapsed_seconds = 0.0) const;

  // Maps a wrapped planner target to the equivalent angle nearest the current
  // continuous accumulated yaw. Returns nullopt for non-finite input.
  static std::optional<double> nearest_equivalent_angle(
    double wrapped_target, double current_continuous_yaw) noexcept;

private:
  GimbalAdapterConfig config_;
  bool valid_configuration_{false};
};

}  // namespace ul_bcp

#endif  // UL_BCP_BRIDGE__GIMBAL_ANGLE_ADAPTER_HPP_
