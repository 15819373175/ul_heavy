#include "ul_bcp_bridge/chassis_data_adapter.hpp"

#include <cmath>

namespace ul_bcp
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kScale = 10000.0;

bool valid_sign(double value) {return value == 1.0 || value == -1.0;}
bool valid_limit(double value) {return std::isfinite(value) && value > 0.0;}

QuaternionValue quaternion_from_rpy(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll * 0.5);
  const double sr = std::sin(roll * 0.5);
  const double cp = std::cos(pitch * 0.5);
  const double sp = std::sin(pitch * 0.5);
  const double cy = std::cos(yaw * 0.5);
  const double sy = std::sin(yaw * 0.5);
  return {
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
    cr * cp * cy + sr * sp * sy};
}
}

ChassisDataAdapter::ChassisDataAdapter(ChassisDataAdapterConfig config)
: config_(config)
{
  valid_configuration_ =
    valid_sign(config_.odom_x_sign) && valid_sign(config_.odom_y_sign) &&
    valid_sign(config_.odom_yaw_sign) && valid_sign(config_.imu_roll_sign) &&
    valid_sign(config_.imu_pitch_sign) && valid_sign(config_.imu_yaw_sign) &&
    valid_sign(config_.imu_gyro_x_sign) && valid_sign(config_.imu_gyro_y_sign) &&
    valid_sign(config_.imu_gyro_z_sign) && valid_sign(config_.imu_accel_x_sign) &&
    valid_sign(config_.imu_accel_y_sign) && valid_sign(config_.imu_accel_z_sign) &&
    valid_limit(config_.max_abs_odom_linear_velocity) &&
    valid_limit(config_.max_abs_odom_angular_velocity) &&
    valid_limit(config_.max_abs_gyro_rad_s) && valid_limit(config_.max_abs_accel_mps2);
}

bool ChassisDataAdapter::valid_configuration() const noexcept {return valid_configuration_;}

std::optional<ChassisOdometryValue> ChassisDataAdapter::odometry(
  const ChassisOdometryRaw & raw) const
{
  if (!valid_configuration_) return std::nullopt;
  ChassisOdometryValue value;
  value.velocity_x = config_.odom_x_sign * raw.velocity_x / kScale;
  value.velocity_y = config_.odom_y_sign * raw.velocity_y / kScale;
  value.angular_velocity = config_.odom_yaw_sign * raw.angular_velocity / kScale;
  value.position_x = config_.odom_x_sign * raw.position_x / kScale;
  value.position_y = config_.odom_y_sign * raw.position_y / kScale;
  value.yaw = config_.odom_yaw_sign * raw.yaw / kScale;
  if (std::abs(value.velocity_x) > config_.max_abs_odom_linear_velocity ||
    std::abs(value.velocity_y) > config_.max_abs_odom_linear_velocity ||
    std::abs(value.angular_velocity) > config_.max_abs_odom_angular_velocity)
  {
    return std::nullopt;
  }
  value.orientation = quaternion_from_rpy(0.0, 0.0, value.yaw);
  return value;
}

std::optional<ChassisImuValue> ChassisDataAdapter::imu(const ChassisImuRaw & raw) const
{
  if (!valid_configuration_) return std::nullopt;
  ChassisImuValue value;
  value.yaw = config_.imu_yaw_sign * raw.yaw_deg_scaled / kScale * kPi / 180.0;
  value.pitch = config_.imu_pitch_sign * raw.pitch_deg_scaled / kScale * kPi / 180.0;
  value.roll = config_.imu_roll_sign * raw.roll_deg_scaled / kScale * kPi / 180.0;
  // Gyroscope values are already rad/s in the H723 source. Do not convert again.
  value.gyro_x = config_.imu_gyro_x_sign * raw.gyro_x_scaled / kScale;
  value.gyro_y = config_.imu_gyro_y_sign * raw.gyro_y_scaled / kScale;
  value.gyro_z = config_.imu_gyro_z_sign * raw.gyro_z_scaled / kScale;
  value.accel_x = config_.imu_accel_x_sign * raw.accel_x_scaled / kScale;
  value.accel_y = config_.imu_accel_y_sign * raw.accel_y_scaled / kScale;
  value.accel_z = config_.imu_accel_z_sign * raw.accel_z_scaled / kScale;
  if (std::abs(value.gyro_x) > config_.max_abs_gyro_rad_s ||
    std::abs(value.gyro_y) > config_.max_abs_gyro_rad_s ||
    std::abs(value.gyro_z) > config_.max_abs_gyro_rad_s ||
    std::abs(value.accel_x) > config_.max_abs_accel_mps2 ||
    std::abs(value.accel_y) > config_.max_abs_accel_mps2 ||
    std::abs(value.accel_z) > config_.max_abs_accel_mps2)
  {
    return std::nullopt;
  }
  value.orientation = quaternion_from_rpy(value.roll, value.pitch, value.yaw);
  return value;
}

}  // namespace ul_bcp
